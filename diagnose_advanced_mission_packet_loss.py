"""Diagnose missing mission retransmission and ACK replay."""

import os

os.environ["MAVLINK20"] = "1"

import time

from pymavlink import mavutil
from advanced_mission_protocol import AdvancedMissionReceiver
from advanced_qgc_communication import AdvancedCommunication

M = mavutil.mavlink


class Coordinator:

    def __init__(self):
        self.generation = 0
        self.upload = None
        self.status = "IDLE"
        self.ready = False
        self.closing = False
        self.ticks = 0

    def replace(self, upload):
        self.upload = upload
        self.generation += 1
        self.status = "PREPARING"
        return self.generation

    def clear(self):
        self.upload = None
        self.generation += 1
        self.status = "IDLE"
        return self.generation

    def tick(self):
        self.ticks += 1

        if self.closing:
            self.status = "CLOSED"

        return self.status

    def close(self):
        self.closing = True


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

    server = None
    client = None
    service = None

    try:

        server = mavutil.mavlink_connection(
            "udpin:127.0.0.1:0",
            source_system=42,
            source_component=1,
        )

        client = mavutil.mavlink_connection(
            "udpin:127.0.0.1:0",
            source_system=255,
            source_component=190,
        )

        address = server.port.getsockname()

        assert address != client.port.getsockname()

        client.clients.add(address)
        client.clients_last_alive[address] = time.time()

        coordinator = Coordinator()

        receiver = AdvancedMissionReceiver(
            server,
            coordinator,
            settings,
            M,
            upload_timeout=2.0,
        )

        service = AdvancedCommunication(
            server,
            receiver,
            coordinator,
        )

        def receive(kind, timeout):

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

            return None

        def require(kind, timeout=1.0):

            message = receive(kind, timeout)

            assert message is not None, (
                f"Expected {kind} not received"
            )

            return message

        def count():

            client.mav.mission_count_send(
                42, 1, 3, 0
            )

        points = [
            (54.18, 12.09),
            (54.18015, 12.09),
            (54.18055, 12.09015),
        ]

        def item(seq):

            lat, lon = points[seq]

            client.mav.mission_item_int_send(
                42, 1, seq, 5,
                M.MAV_CMD_NAV_WAYPOINT,
                0, 1,
                0, 0, 0, 0,
                round(lat * 1e7),
                round(lon * 1e7),
                0, 0,
            )

        print("\nEXPERIMENT A: Lost waypoint request")

        count()

        first = require("MISSION_REQUEST_INT")

        assert first.seq == 0

        print("First request received and deliberately discarded")

        before = coordinator.ticks

        retry = receive(
            "MISSION_REQUEST_INT",
            timeout=1.2,
        )

        print("RETRANSMITTED REQUEST:", retry)
        print("UPLOAD STILL ACTIVE:", receiver.receiving)
        print("BACKEND GENERATION:", coordinator.generation)
        print("COORDINATOR TICKS:", coordinator.ticks - before)

        assert coordinator.generation == 0
        assert coordinator.ticks > before

        missing_retry = retry is None

        if missing_retry:
            print("REPRODUCED: No periodic request retransmission")
        else:
            print("OBSERVED: Request retransmission available")

        ack = require("MISSION_ACK", timeout=3.0)

        assert ack.type == M.MAV_MISSION_OPERATION_CANCELLED
        assert not receiver.receiving

        print("PASS: Incomplete transaction safely cancelled")

        print("\nEXPERIMENT B: Lost final acknowledgement")

        count()

        for seq in range(3):

            request = require("MISSION_REQUEST_INT")

            assert request.seq == seq

            item(seq)

        ack = require("MISSION_ACK")

        assert ack.type == M.MAV_MISSION_ACCEPTED
        assert coordinator.generation == 1

        original = coordinator.upload

        print("Final accepted ACK received and deliberately discarded")
        print("ACCEPTED GENERATION:", coordinator.generation)

        item(2)

        replay = receive(
            "MISSION_ACK",
            timeout=1.2,
        )

        print("REPLAYED ACK:", replay)
        print("GENERATION AFTER RETRY:", coordinator.generation)

        assert coordinator.generation == 1
        assert coordinator.upload is original

        missing_replay = replay is None

        if missing_replay:
            print("REPRODUCED: Final ACK is not replayed")
        else:
            print("OBSERVED: Final ACK replay available")

        print("PASS: Duplicate final item did not create another generation")

        print("\nEXPERIMENT C: Fresh transaction after packet loss")

        count()

        for seq in range(3):

            request = require("MISSION_REQUEST_INT")

            assert request.seq == seq

            item(seq)

        ack = require("MISSION_ACK")

        assert ack.type == M.MAV_MISSION_ACCEPTED
        assert coordinator.generation == 2

        print("PASS: Fresh upload succeeds")
        print("PASS: Generation increments exactly once")

        print("\n========== DIAGNOSTIC SUMMARY ==========")

        print("MISSING REQUEST RETRY:", missing_retry)
        print("MISSING FINAL ACK REPLAY:", missing_replay)

        print("COMMUNICATION:", service.get_diagnostics())

        assert service.shutdown(2.0)
        assert server.port.fileno() == -1

        print("PASS: Confirmed service shutdown")

    finally:

        if service is not None and not service.closed:
            service.shutdown(2.0)

        if client is not None:
            client.close()

        if server is not None and server.port.fileno() != -1:
            server.close()

    assert client.port.fileno() == -1
    assert server.port.fileno() == -1

    print("PASS: Both UDP sockets released")
    print("\nPACKET LOSS DIAGNOSTIC COMPLETE")


if __name__ == "__main__":
    main()
