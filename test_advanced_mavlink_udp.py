"""Genuine localhost MAVLink 2 UDP mission transaction validation."""

import os

os.environ["MAVLINK20"] = "1"

import time
import socket
import threading
import multiprocessing as mp

import psutil

from pymavlink import mavutil

from advanced_mission_protocol import AdvancedMissionReceiver
from advanced_qgc_communication import AdvancedCommunication


M = mavutil.mavlink
checks = []


def check(name, condition):
    checks.append(bool(condition))

    print(
        ("PASS" if condition else "FAIL") + " | " + name,
        flush=True,
    )


class Coordinator:

    def __init__(self):
        self.generation = 0
        self.upload = None
        self.reject = False
        self.ready = False
        self.status = "IDLE"
        self.ticks = 0
        self.closing = False
        self.start_calls = 0

    def replace(self, upload):

        if self.reject:
            raise RuntimeError("Injected backend rejection")

        self.upload = upload
        self.generation += 1
        self.ready = False
        self.status = "PREPARING"

        return self.generation

    def clear(self):

        if self.reject:
            raise RuntimeError("Injected clear rejection")

        self.upload = None
        self.generation += 1
        self.ready = False
        self.status = "IDLE"

        return self.generation

    def tick(self):
        self.ticks += 1

        if self.closing:
            self.status = "CLOSED"

        return self.status

    def start(self):
        self.start_calls += 1
        return True

    def close(self):
        self.closing = True
        self.ready = False


def settings():

    return dict(
        vessel_position=(54.18, 12.09),
        initial_soc=80.0,
        initial_speed_mps=1.0,
        deadline_s=300.0,
        wind_mode="MANUAL",
        wind_speed=7.0,
        wind_direction=270.0,
    )


def main():

    process = psutil.Process()

    def sockets():
        return {
            (str(c.laddr), str(c.raddr), c.status)
            for c in process.net_connections(kind="inet")
        }

    before_sockets = sockets()

    before_threads = {
        t.ident for t in threading.enumerate()
    }

    before_children = {
        p.pid for p in mp.active_children()
    }

    server = None
    client = None
    service = None

    try:

        print("\nEXPERIMENT A: Genuine UDP initialization")

        server = mavutil.mavlink_connection(
            "udpin:127.0.0.1:0",
            source_system=42,
            source_component=1,
        )

        port = server.port.getsockname()[1]

        client = mavutil.mavlink_connection(
            "udpin:127.0.0.1:0",
            source_system=255,
            source_component=190,
        )

        server_address = server.port.getsockname()
        client_address = client.port.getsockname()

        assert server_address[1] != client_address[1]

        client.clients.add(server_address)
        client.clients_last_alive[server_address] = time.time()

        print("SERVER ADDRESS:", server_address)
        print("CLIENT ADDRESS:", client_address)

        print("SERVER PORT:", port)

        coordinator = Coordinator()

        receiver = AdvancedMissionReceiver(
            server,
            coordinator,
            settings,
            M,
            upload_timeout=1.0,
        )

        service = AdvancedCommunication(
            server,
            receiver,
            coordinator,
            maximum_messages=64,
        )

        check("Real UDP server socket", isinstance(server.port, socket.socket))
        check("Real UDP client socket", isinstance(client.port, socket.socket))
        check("Server bound to localhost", server.port.getsockname()[0] == "127.0.0.1")
        check("Valid dynamically assigned port", port > 0)
        check("MAVLink 2 selected", str(M.WIRE_PROTOCOL_VERSION) == "2.0")
        check("Coordinator initially idle", coordinator.status == "IDLE")

        def receive(kind, timeout=3.0):

            deadline = time.monotonic() + timeout

            while time.monotonic() < deadline:

                service.step()

                for _ in range(64):

                    message = client.recv_match(
                        blocking=False
                    )

                    if message is None:
                        break

                    if message.get_type() == kind:
                        return message

                time.sleep(0.002)

            raise TimeoutError(
                f"No {kind} received within {timeout}s"
            )

        def count(n, target=42):

            client.mav.mission_count_send(
                target, 1, n, 0
            )

        def item(
            seq,
            lat,
            lon,
            command=M.MAV_CMD_NAV_WAYPOINT,
        ):

            client.mav.mission_item_int_send(
                42,
                1,
                seq,
                5,
                command,
                0,
                1,
                0, 0, 0, 0,
                round(lat * 1e7),
                round(lon * 1e7),
                0,
                0,
            )

        points = [
            (54.18, 12.09),
            (54.18015, 12.09),
            (54.18055, 12.09015),
        ]

        def upload():

            count(len(points))

            for seq, point in enumerate(points):

                request = receive(
                    "MISSION_REQUEST_INT"
                )

                if request.seq != seq:
                    raise RuntimeError(
                        f"Unexpected sequence: {request.seq}"
                    )

                item(seq, *point)

            return receive("MISSION_ACK")

        print("\nEXPERIMENT B: Genuine mission upload")

        started = time.monotonic()

        count(3)

        request = receive("MISSION_REQUEST_INT")

        check("First request received over UDP", request.seq == 0)
        check("Correct server system ID", request.get_srcSystem() == 42)
        check("Correct server component ID", request.get_srcComponent() == 1)
        check("Request addressed to GCS", request.target_system == 255)
        check("Correct GCS component", request.target_component == 190)
        check("Mission type preserved", request.mission_type == 0)
        check("No backend acceptance before items", coordinator.generation == 0)
        check("START blocked during upload", not service.ready)

        item(0, *points[0])

        request = receive("MISSION_REQUEST_INT")

        check("Second item requested", request.seq == 1)

        item(1, *points[1])

        request = receive("MISSION_REQUEST_INT")

        check("Third item requested", request.seq == 2)
        check("Incomplete mission not accepted", coordinator.generation == 0)

        item(2, *points[2])

        ack = receive("MISSION_ACK")

        elapsed = time.monotonic() - started

        check("Genuine accepted ACK", ack.type == M.MAV_MISSION_ACCEPTED)
        check("ACK addressed to correct GCS", ack.target_system == 255 and ack.target_component == 190)
        check("ACK mission type correct", ack.mission_type == 0)
        check("Exactly one accepted generation", coordinator.generation == 1)
        check("Upload transaction released", not receiver.receiving)
        check("All protocol items retained", len(receiver.items) == 3)
        check("Two mandatory navigation waypoints", len(coordinator.upload.config.waypoints) == 2)
        check("Planned Home preserved", coordinator.upload.planned_home == points[0])
        check("Waypoint coordinates preserved", tuple(coordinator.upload.config.waypoints) == tuple(points[1:]))
        check("Backend still PREPARING", coordinator.status == "PREPARING")
        check("Upload ACK does not imply START readiness", not service.ready)

        print("UPLOAD ROUND TRIP S:", elapsed)

        original = coordinator.upload

        print("\nEXPERIMENT C: Genuine mission download")

        client.mav.mission_request_list_send(
            42, 1, 0
        )

        reply = receive("MISSION_COUNT")

        check("Downloaded count correct", reply.count == 3)

        for seq, point in enumerate(points):

            client.mav.mission_request_int_send(
                42, 1, seq, 0
            )

            reply = receive("MISSION_ITEM_INT")

            check(
                f"Downloaded item {seq} sequence correct",
                reply.seq == seq,
            )

            check(
                f"Downloaded item {seq} coordinates correct",
                (
                    reply.x / 1e7,
                    reply.y / 1e7,
                ) == point,
            )

        client.mav.mission_request_int_send(
            42, 1, 99, 0
        )

        ack = receive("MISSION_ACK")

        check(
            "Invalid download sequence rejected",
            ack.type == M.MAV_MISSION_INVALID_SEQUENCE,
        )

        print("\nEXPERIMENT D: Genuine backend rejection")

        coordinator.reject = True

        ack = upload()

        check("Negative ACK transmitted", ack.type == M.MAV_MISSION_DENIED)
        check("Rejected upload preserves generation", coordinator.generation == 1)
        check("Rejected upload preserves mission", coordinator.upload is original)
        check("Previous protocol items preserved", len(receiver.items) == 3)

        coordinator.reject = False

        print("\nEXPERIMENT E: Genuine invalid upload")

        count(2)

        request = receive("MISSION_REQUEST_INT")

        check("Invalid transaction begins normally", request.seq == 0)

        item(
            0,
            *points[0],
            command=M.MAV_CMD_NAV_TAKEOFF,
        )

        ack = receive("MISSION_ACK")

        check("Unsupported command negative ACK", ack.type == M.MAV_MISSION_UNSUPPORTED)
        check("Invalid mission preserves generation", coordinator.generation == 1)
        check("Invalid transaction released", not receiver.receiving)

        print("\nEXPERIMENT F: Genuine interrupted upload")

        count(3)

        request = receive("MISSION_REQUEST_INT")

        check("Interrupted transaction opened", request.seq == 0)

        item(0, *points[0])

        request = receive("MISSION_REQUEST_INT")

        check("Next item requested", request.seq == 1)

        ticks_before = coordinator.ticks
        started = time.monotonic()

        ack = receive(
            "MISSION_ACK",
            timeout=3.0,
        )

        elapsed = time.monotonic() - started

        check("Timeout ACK transmitted over UDP", ack.type == M.MAV_MISSION_OPERATION_CANCELLED)
        check("Timed-out transaction released", not receiver.receiving)
        check("Timeout preserves accepted mission", coordinator.upload is original)
        check("Coordinator progressed during timeout", coordinator.ticks > ticks_before)
        check("Upload timeout recorded", service.get_diagnostics()["upload_timeouts"] == 1)

        print("TIMEOUT RESPONSE S:", elapsed)

        print("\nEXPERIMENT G: Fresh replacement after timeout")

        ack = upload()

        check("Fresh upload succeeds", ack.type == M.MAV_MISSION_ACCEPTED)
        check("Generation incremented exactly once", coordinator.generation == 2)
        check("Fresh mission object installed", coordinator.upload is not original)

        print("\nEXPERIMENT H: Genuine mission clearing")

        client.mav.mission_clear_all_send(
            42, 1, 0
        )

        ack = receive("MISSION_ACK")

        check("Clear accepted over UDP", ack.type == M.MAV_MISSION_ACCEPTED)
        check("Coordinator mission cleared", coordinator.upload is None)
        check("Protocol mission cleared", not receiver.items)
        check("Generation advanced", coordinator.generation == 3)

        client.mav.mission_request_list_send(
            42, 1, 0
        )

        reply = receive("MISSION_COUNT")

        check("Empty mission download confirmed", reply.count == 0)

        print("\nEXPERIMENT I: Communication diagnostics")

        d = service.get_diagnostics()

        check("Actual messages received", d["messages_received"] > 0)
        check("All test messages handled", d["messages_received"] == d["messages_handled"])
        check("Communication iterations recorded", d["iterations"] > 0)
        check("No connection interruptions", d["connection_interruptions"] == 0)
        check("No unintended START", coordinator.start_calls == 0)

        print("COMMUNICATION DIAGNOSTICS:", d)

        print("\nEXPERIMENT J: Confirmed shutdown")

        check("Service shutdown confirmed", service.shutdown(2.0))
        check("Coordinator CLOSED", coordinator.status == "CLOSED")
        check("Communication CLOSED", service.closed)
        check("Server socket released", server.port.fileno() == -1)
        check("Repeated shutdown idempotent", service.shutdown(0))

    finally:

        if service is not None and not service.closed:
            service.shutdown(2.0)

        if client is not None:
            client.close()

        if server is not None and server.port.fileno() != -1:
            server.close()

    print("\nEXPERIMENT K: Resource verification")

    check("No additional network sockets", sockets() - before_sockets == set())

    check(
        "No additional threads",
        {
            t.ident for t in threading.enumerate()
        } - before_threads == set(),
    )

    check(
        "No additional multiprocessing children",
        {
            p.pid for p in mp.active_children()
        } - before_children == set(),
    )

    print(
        f"\nGENUINE UDP CHECKS PASSED: "
        f"{sum(checks)} / {len(checks)}",
        flush=True,
    )

    return 0 if all(checks) else 1


if __name__ == "__main__":
    mp.freeze_support()
    raise SystemExit(main())
