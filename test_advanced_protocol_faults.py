"""Targeted protocol fault validation using genuine MAVLink UDP."""

import os

os.environ["MAVLINK20"] = "1"

import math
import time
import threading
import multiprocessing
from collections import deque

import psutil
from pymavlink import mavutil

from advanced_mission_protocol import AdvancedMissionReceiver
from advanced_qgc_communication import AdvancedCommunication
from test_advanced_mission_protocol import settings


M = mavutil.mavlink
checks = []


def check(name, condition):
    result = bool(condition)
    checks.append(result)

    print(
        ("PASS" if result else "FAIL") + " | " + name,
        flush=True,
    )

    if not result:
        raise AssertionError(name)


class Coordinator:
    """Controlled backend: no numerical execution."""

    def __init__(self):
        self.generation = 0
        self.upload = None
        self.status = "IDLE"
        self.ready = False
        self.ticks = 0
        self.closing = False
        self.starts = 0

    def replace(self, upload):
        self.generation += 1
        self.upload = upload
        self.status = "PREPARING"
        return True

    def clear(self):
        self.generation += 1
        self.upload = None
        self.status = "IDLE"
        return True

    def tick(self):
        self.ticks += 1

        if self.closing:
            self.status = "CLOSED"

        return self.status

    def close(self):
        self.closing = True

    def start(self):
        self.starts += 1
        raise AssertionError("Unexpected START")


def sockets():
    return {
        (c.fd, c.family, c.type, c.laddr, c.raddr)
        for c in psutil.Process().net_connections(kind="inet")
    }


def threads():
    return {
        t.ident for t in threading.enumerate()
    }


def children():
    return {
        p.pid for p in multiprocessing.active_children()
    }


def main():

    baseline_sockets = sockets()
    baseline_threads = threads()
    baseline_children = children()

    server = None
    client = None
    foreign = None
    service = None

    now = [0.0]
    coordinator = Coordinator()
    inbox = deque()

    points = [
        (54.18, 12.09),
        (54.18015, 12.09),
        (54.18055, 12.09015),
    ]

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

        foreign = mavutil.mavlink_connection(
            "udpin:127.0.0.1:0",
            source_system=254,
            source_component=190,
        )

        address = server.port.getsockname()

        for endpoint in (client, foreign):
            endpoint.clients.add(address)
            endpoint.clients_last_alive[address] = time.time()

        receiver = AdvancedMissionReceiver(
            server,
            coordinator,
            settings,
            M,
            clock=lambda: now[0],
            upload_timeout=5.0,
            request_retry_interval=0.5,
            maximum_request_retries=2,
            ack_replay_window=5.0,
        )

        service = AdvancedCommunication(
            server,
            receiver,
            coordinator,
        )

        def pump():
            service.step()

            while True:
                message = client.recv_match(blocking=False)

                if message is None:
                    break

                inbox.append(message)

            # Drain foreign endpoint independently.
            while foreign.recv_match(blocking=False) is not None:
                pass

        def receive(kind, timeout=2.0):
            deadline = time.monotonic() + timeout

            while time.monotonic() < deadline:
                pump()

                for message in list(inbox):
                    if message.get_type() == kind:
                        inbox.remove(message)
                        return message

                time.sleep(0.002)

            raise TimeoutError(
                f"Expected {kind}; inbox={list(inbox)}"
            )

        def wait_handled(before, timeout=2.0):
            deadline = time.monotonic() + timeout

            while time.monotonic() < deadline:
                pump()

                if service.messages_handled > before:
                    return

                time.sleep(0.002)

            raise TimeoutError("Message was not handled")

        def quiet(duration=0.05):
            deadline = time.monotonic() + duration

            while time.monotonic() < deadline:
                pump()
                time.sleep(0.002)

        def count():
            client.mav.mission_count_send(
                42, 1, 3, 0
            )

        def item(
            seq,
            endpoint=None,
            offset=0,
            heading=None,
            param1=0.0,
        ):
            endpoint = endpoint or client

            if heading is None:
                heading = float("nan")

            lat, lon = points[seq]

            endpoint.mav.mission_item_int_send(
                42, 1, seq, 5,
                M.MAV_CMD_NAV_WAYPOINT,
                0, 1,
                param1, 0, 0, heading,
                round(lat * 1e7) + offset,
                round(lon * 1e7),
                0, 0,
            )

        def request(seq):
            message = receive("MISSION_REQUEST_INT")

            check(
                f"Requested sequence {seq}",
                message.seq == seq,
            )

            return message

        def accepted():
            message = receive("MISSION_ACK")

            check(
                "Accepted ACK",
                message.type == M.MAV_MISSION_ACCEPTED,
            )

            check(
                "ACK addressed to original GCS",
                message.target_system == 255
                and message.target_component == 190,
            )

        def cancelled():
            message = receive("MISSION_ACK")

            check(
                "Cancellation ACK",
                message.type == M.MAV_MISSION_OPERATION_CANCELLED,
            )

        def no_ack():
            quiet()

            check(
                "No unexpected ACK",
                not any(
                    m.get_type() == "MISSION_ACK"
                    for m in inbox
                ),
            )

        print("\nEXPERIMENT A: Successful recovery from lost request")

        count()

        request(0)

        print("First request deliberately discarded")

        ticks_before = coordinator.ticks

        now[0] += 0.5

        request(0)

        check(
            "Request retransmitted",
            receiver.total_request_retries == 1,
        )

        check(
            "Coordinator progressed during packet loss",
            coordinator.ticks > ticks_before,
        )

        check(
            "Retry did not expire upload",
            receiver.total_upload_expirations == 0,
        )

        check(
            "No premature backend acceptance",
            coordinator.generation == 0,
        )

        item(0)
        request(1)

        item(1)
        request(2)

        item(2)
        accepted()

        check(
            "Recovered upload accepted exactly once",
            coordinator.generation == 1,
        )

        check(
            "Recovered transaction released",
            not receiver.receiving,
        )

        check(
            "All three protocol items retained",
            len(receiver.items) == 3,
        )

        check(
            "Decoded final heading is NaN",
            math.isnan(receiver.items[-1].param4),
        )

        original_upload = coordinator.upload

        print("\nEXPERIMENT B: NaN final ACK replay")

        print("Original final ACK deliberately discarded")

        item(2)

        accepted()

        check(
            "NaN retransmission replays final ACK",
            receiver.total_ack_replays == 1,
        )

        check(
            "Replay does not create another generation",
            coordinator.generation == 1,
        )

        check(
            "Original upload identity preserved",
            coordinator.upload is original_upload,
        )

        item(2)
        accepted()

        check(
            "Repeated NaN replay succeeds",
            receiver.total_ack_replays == 2,
        )

        print("\nEXPERIMENT C: Changed payload protection")

        before = service.messages_handled
        item(2, offset=1)
        wait_handled(before)
        no_ack()

        before = service.messages_handled
        item(2, heading=0.0)
        wait_handled(before)
        no_ack()

        before = service.messages_handled
        item(2, param1=1.0)
        wait_handled(before)
        no_ack()

        check(
            "Changed payloads did not replay ACK",
            receiver.total_ack_replays == 2,
        )

        check(
            "Changed payloads preserve generation",
            coordinator.generation == 1,
        )

        print("\nEXPERIMENT D: Foreign sender protection")

        before = service.messages_handled

        item(2, endpoint=foreign)

        wait_handled(before)
        no_ack()

        check(
            "Foreign sender did not replay ACK",
            receiver.total_ack_replays == 2,
        )

        check(
            "Foreign sender preserves upload",
            coordinator.upload is original_upload,
        )

        print("\nEXPERIMENT E: Incoming-message expiration")

        count()
        request(0)

        now[0] += 5.0

        # Do not call pump() before sending this message.
        # The receiver must expire inside handle_message().

        item(0)

        cancelled()

        check(
            "Incoming message expired transaction",
            not receiver.receiving,
        )

        check(
            "Receiver counted expiration exactly once",
            receiver.total_upload_expirations == 1,
        )

        check(
            "Service counted internal expiration",
            service.upload_timeouts == 1,
        )

        quiet()

        check(
            "Subsequent ticks do not double count",
            service.upload_timeouts == 1
            and receiver.total_upload_expirations == 1,
        )

        check(
            "Inactivity not classified as retry exhaustion",
            receiver.retry_exhaustions == 0,
        )

        check(
            "Expired upload preserves accepted mission",
            coordinator.upload is original_upload,
        )

        print("\nEXPERIMENT F: Idle expiration")

        count()
        request(0)

        now[0] += 5.0

        cancelled()

        check(
            "Idle expiration counted by receiver",
            receiver.total_upload_expirations == 2,
        )

        check(
            "Idle expiration counted by service",
            service.upload_timeouts == 2,
        )

        quiet()

        check(
            "Idle expiration counted only once",
            service.upload_timeouts == 2,
        )

        print("\nEXPERIMENT G: Retry exhaustion")

        count()
        request(0)

        now[0] += 0.5
        request(0)

        now[0] += 0.5
        request(0)

        check(
            "Retry budget consumed",
            receiver.request_retries == 2,
        )

        check(
            "No premature expiration",
            receiver.total_upload_expirations == 2,
        )

        now[0] += 0.5

        cancelled()

        check(
            "Retry exhaustion classified correctly",
            receiver.retry_exhaustions == 1,
        )

        check(
            "Retry exhaustion included in expirations",
            receiver.total_upload_expirations == 3,
        )

        check(
            "Service includes retry exhaustion",
            service.upload_timeouts == 3,
        )

        quiet()

        check(
            "Retry exhaustion counted only once",
            service.upload_timeouts == 3
            and receiver.retry_exhaustions == 1,
        )

        check(
            "Retry exhaustion preserves generation",
            coordinator.generation == 1,
        )

        print("\nEXPERIMENT H: Fresh transaction after faults")

        count()
        request(0)

        item(0)
        request(1)

        item(1)
        request(2)

        item(2)
        accepted()

        check(
            "Fresh upload increments generation once",
            coordinator.generation == 2,
        )

        check(
            "Fresh mission replaces original object",
            coordinator.upload is not original_upload,
        )

        check(
            "No unintended START",
            coordinator.starts == 0,
        )

        check(
            "All expiration diagnostics consistent",
            receiver.total_upload_expirations
            == service.upload_timeouts
            == 3,
        )

        print(
            "\nRECOVERY DIAGNOSTICS:",
            receiver.get_recovery_diagnostics(),
        )

        print(
            "COMMUNICATION DIAGNOSTICS:",
            service.get_diagnostics(),
        )

        print("\nEXPERIMENT I: Confirmed shutdown")

        check(
            "Service shutdown confirmed",
            service.shutdown(timeout=2.0),
        )

        check(
            "Coordinator CLOSED",
            coordinator.status == "CLOSED",
        )

        check(
            "Server socket released",
            server.port.fileno() == -1,
        )

    finally:

        if service is not None and not service.closed:
            service.shutdown(timeout=2.0)

        for endpoint in (client, foreign, server):
            if endpoint is not None:
                if endpoint.port.fileno() != -1:
                    endpoint.close()

    check(
        "No additional network sockets",
        sockets() <= baseline_sockets,
    )

    check(
        "No additional threads",
        threads() <= baseline_threads,
    )

    check(
        "No additional multiprocessing children",
        children() <= baseline_children,
    )

    print(
        f"\nTARGETED PROTOCOL FAULT CHECKS PASSED: "
        f"{sum(checks)} / {len(checks)}"
    )


if __name__ == "__main__":
    main()
