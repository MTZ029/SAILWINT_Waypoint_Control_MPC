"""Deterministic validation of advanced mission recovery."""

import os

os.environ["MAVLINK20"] = "1"

from types import SimpleNamespace
from pymavlink import mavutil
from advanced_mission_protocol import AdvancedMissionReceiver
from test_advanced_mission_protocol import (
    Recorder,
    Coordinator,
    settings,
)

M = mavutil.mavlink
checks = []


def check(name, condition):
    checks.append(bool(condition))
    print(
        ("PASS" if condition else "FAIL") + " | " + name,
        flush=True,
    )


def main():

    recorder = Recorder()
    coordinator = Coordinator(recorder.events)
    now = [0.0]

    receiver = AdvancedMissionReceiver(
        SimpleNamespace(mav=recorder),
        coordinator,
        settings,
        M,
        clock=lambda: now[0],
    )

    points = [
        (54.18, 12.09),
        (54.18015, 12.09),
        (54.18055, 12.09015),
    ]

    def send(message, system=255, component=190):
        message._header.srcSystem = system
        message._header.srcComponent = component
        receiver.handle_message(message)

    def count(n=3, system=255):
        send(
            M.MAVLink_mission_count_message(42, 1, n, 0),
            system,
        )

    def item(seq, system=255, component=190, offset=0):
        lat, lon = points[seq]

        send(
            M.MAVLink_mission_item_int_message(
                42, 1, seq, 5,
                M.MAV_CMD_NAV_WAYPOINT,
                0, 1,
                0, 0, 0, 0,
                round(lat * 1e7) + offset,
                round(lon * 1e7),
                0, 0,
            ),
            system,
            component,
        )

    def events(name):
        return [
            args for event, args in recorder.events
            if event == name
        ]

    def requests():
        return events("mission_request_int_send")

    def acks():
        return events("mission_ack_send")

    def advance(dt):
        now[0] += dt
        return receiver.tick()

    def upload():
        count()
        for seq in range(3):
            item(seq)

    print("\nEXPERIMENT A: Lost first request")

    count()

    check("Initial request transmitted", len(requests()) == 1)
    check("Initial request sequence zero", requests()[-1][2] == 0)

    check("No early cancellation", not advance(0.25))
    check("No early retry", len(requests()) == 1)

    check("Retry is not a timeout", not advance(0.25))
    check("First request retransmitted", len(requests()) == 2)
    check("Correct retry sequence", requests()[-1][2] == 0)
    check("Retry counter incremented", receiver.request_retries == 1)
    check("No premature backend acceptance", coordinator.generation == 0)

    item(0)

    check("Valid item advances sequence", requests()[-1][2] == 1)
    check("Valid item resets retry counter", receiver.request_retries == 0)

    print("\nEXPERIMENT B: Lost intermediate request")

    advance(0.5)

    check("Intermediate request retransmitted", requests()[-1][2] == 1)
    check("Intermediate retry counted", receiver.request_retries == 1)

    item(1)

    check("Next sequence requested", requests()[-1][2] == 2)
    check("New sequence receives fresh budget", receiver.request_retries == 0)

    item(2)

    check("Upload accepted", acks()[-1][2] == M.MAV_MISSION_ACCEPTED)
    check("Exactly one generation", coordinator.generation == 1)
    check("Transaction released", not receiver.receiving)

    original = coordinator.upload

    print("\nEXPERIMENT C: Final ACK replay")

    before = len(acks())

    item(2)

    check("Duplicate final item replays ACK", len(acks()) == before + 1)
    check("Replay is accepted ACK", acks()[-1][2] == M.MAV_MISSION_ACCEPTED)
    check("Replay preserves generation", coordinator.generation == 1)
    check("Replay preserves mission identity", coordinator.upload is original)
    check("Replay counter incremented", receiver.total_ack_replays == 1)

    item(2)

    check("Repeated ACK loss recoverable", receiver.total_ack_replays == 2)
    check("Repeated replay preserves generation", coordinator.generation == 1)

    print("\nEXPERIMENT D: Replay identity protection")

    before = len(acks())

    item(2, system=254)
    check("Foreign system cannot replay ACK", len(acks()) == before)

    item(2, component=191)
    check("Foreign component cannot replay ACK", len(acks()) == before)

    item(2, offset=1)
    check("Different coordinates cannot replay ACK", len(acks()) == before)

    item(1)
    check("Intermediate item cannot replay ACK", len(acks()) == before)

    check("Mismatches preserve generation", coordinator.generation == 1)

    print("\nEXPERIMENT E: Replay expiry")

    advance(4.5)

    item(2)

    check("Replay available before expiry", len(acks()) == before + 1)

    advance(0.5)

    before = len(acks())

    item(2)

    check("Expired ACK not replayed", len(acks()) == before)
    check(
        "Expired cache released",
        not receiver.get_recovery_diagnostics()["ack_replay_available"],
    )

    print("\nEXPERIMENT F: Maximum retry exhaustion")

    count()

    before = len(requests())

    for _ in range(5):
        check("Retry does not cancel early", not advance(0.5))

    check("Exactly five retries transmitted", len(requests()) == before + 5)
    check("Retry budget exhausted", receiver.request_retries == 5)

    check("Next timer cancels upload", advance(0.5))
    check("Cancellation ACK", acks()[-1][2] == M.MAV_MISSION_OPERATION_CANCELLED)
    check("Cancelled transaction released", not receiver.receiving)
    check("Retry exhaustion counted", receiver.retry_exhaustions == 1)
    check("Previous mission preserved", coordinator.upload is original)
    check("Generation preserved", coordinator.generation == 1)

    before = len(requests())

    advance(10.0)

    check("No requests after cancellation", len(requests()) == before)

    print("\nEXPERIMENT G: Duplicate COUNT and wrong sequence")

    count()
    item(0)

    activity = receiver.last_activity
    pending = tuple(receiver.pending)

    count()

    check("Duplicate COUNT preserves received items", tuple(receiver.pending) == pending)
    check("Duplicate COUNT preserves inactivity timer", receiver.last_activity == activity)
    check("Duplicate COUNT consumes retry budget", receiver.request_retries == 1)

    before = len(requests())

    for _ in range(20):
        item(0)

    check("Incorrect item flood remains bounded", len(requests()) == before + 4)
    check("Incorrect items not appended", len(receiver.pending) == 1)
    check("Incorrect items do not extend timeout", receiver.last_activity == activity)

    advance(0.5)

    check("Exhausted transaction cancelled", not receiver.receiving)
    check("Flood preserves previous mission", coordinator.upload is original)

    print("\nEXPERIMENT H: New upload invalidates old replay")

    upload()

    check("Fresh generation accepted", coordinator.generation == 2)
    check(
        "New ACK cache available",
        receiver.get_recovery_diagnostics()["ack_replay_available"],
    )

    count()

    check(
        "New transaction invalidates previous cache",
        not receiver.get_recovery_diagnostics()["ack_replay_available"],
    )

    advance(5.0)

    before = len(acks())

    item(2)

    check("Late item after cancellation not acknowledged", len(acks()) == before)
    check("Late item cannot restore upload", not receiver.receiving)
    check("Late item preserves generation", coordinator.generation == 2)

    print("\nEXPERIMENT I: Successful clear invalidates replay")

    upload()

    send(M.MAVLink_mission_clear_all_message(42, 1, 0))

    check("Clear accepted", acks()[-1][2] == M.MAV_MISSION_ACCEPTED)
    check("Backend mission cleared", coordinator.upload is None)
    check("Clear invalidates cache", not receiver.get_recovery_diagnostics()["ack_replay_available"])

    before = len(acks())

    item(2)

    check("Cleared mission ACK cannot reappear", len(acks()) == before)

    print("\nEXPERIMENT J: Invalid recovery configuration")

    cases = [
        ("request_retry_interval", 0),
        ("request_retry_interval", -1),
        ("request_retry_interval", True),
        ("request_retry_interval", float("nan")),
        ("request_retry_interval", float("inf")),
        ("maximum_request_retries", -1),
        ("maximum_request_retries", True),
        ("maximum_request_retries", 1.5),
        ("ack_replay_window", 0),
        ("ack_replay_window", -1),
        ("ack_replay_window", True),
        ("ack_replay_window", float("nan")),
        ("ack_replay_window", float("inf")),
    ]

    for name, value in cases:
        try:
            AdvancedMissionReceiver(
                SimpleNamespace(mav=recorder),
                coordinator,
                settings,
                M,
                **{name: value},
            )
            rejected = False

        except ValueError:
            rejected = True

        check(f"Invalid {name} rejected: {value!r}", rejected)

    print("\nRECOVERY DIAGNOSTICS:", receiver.get_recovery_diagnostics())

    print(
        f"\nCONTROLLED RECOVERY CHECKS PASSED: "
        f"{sum(checks)} / {len(checks)}"
    )

    return 0 if all(checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())
