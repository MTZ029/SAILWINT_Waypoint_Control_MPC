"""Controlled validation of advanced mission upload transactions."""

import os

os.environ["MAVLINK20"] = "1"

from types import SimpleNamespace
from pymavlink import mavutil
from advanced_mission_protocol import AdvancedMissionReceiver


M = mavutil.mavlink
checks = []


def check(name, condition):
    checks.append(bool(condition))
    print(
        ("PASS" if condition else "FAIL") + " | " + name,
        flush=True,
    )


class Recorder:

    def __init__(self):
        self.events = []

    def __getattr__(self, name):
        def send(*args):
            self.events.append((name, args))
        return send


class Coordinator:

    def __init__(self, events):
        self.events = events
        self.generation = 0
        self.upload = None
        self.reject = False

    def replace(self, upload):
        if self.reject:
            raise RuntimeError("Backend unavailable")

        self.upload = upload
        self.generation += 1
        self.events.append(("replace", self.generation))

        return self.generation

    def clear(self):
        if self.reject:
            raise RuntimeError("Backend unavailable")

        self.upload = None
        self.generation += 1
        self.events.append(("clear", self.generation))

        return self.generation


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

    def send(message, system=255, component=190):
        message._header.srcSystem = system
        message._header.srcComponent = component
        receiver.handle_message(message)

    def count(n, system=255, target=42):
        send(
            M.MAVLink_mission_count_message(
                target, 1, n, 0
            ),
            system,
        )

    def item(
        seq,
        lat,
        lon,
        system=255,
        command=M.MAV_CMD_NAV_WAYPOINT,
    ):
        send(
            M.MAVLink_mission_item_int_message(
                42, 1, seq, 5, command,
                0, 1, 0, 0, 0, 0,
                round(lat * 1e7),
                round(lon * 1e7),
                0, 0,
            ),
            system,
        )

    def last_ack():
        for name, args in reversed(recorder.events):
            if name == "mission_ack_send":
                return args[2]
        return None

    def upload():
        count(3)
        item(0, 54.18, 12.09)
        item(1, 54.18015, 12.09)
        item(2, 54.18055, 12.09015)

    print("\nEXPERIMENT A: Valid mission upload")

    check("Initially idle", not receiver.receiving)

    count(3)

    check("Upload opened", receiver.receiving)
    check("No premature backend acceptance", coordinator.generation == 0)

    check(
        "First waypoint requested",
        recorder.events[-1] == (
            "mission_request_int_send",
            (255, 190, 0, 0),
        ),
    )

    item(0, 54.18, 12.09)
    item(1, 54.18015, 12.09)

    check("Incomplete mission not accepted", coordinator.generation == 0)
    check("No premature ACK", last_ack() is None)

    item(2, 54.18055, 12.09015)

    check("Upload completed", not receiver.receiving)
    check("Backend accepted once", coordinator.generation == 1)
    check("Three stored protocol items", len(receiver.items) == 3)
    check("Two mandatory waypoints", len(coordinator.upload.config.waypoints) == 2)

    check(
        "Planned Home preserved",
        coordinator.upload.planned_home == (54.18, 12.09),
    )

    check(
        "Backend acceptance precedes ACK",
        recorder.events[-2][0] == "replace"
        and recorder.events[-1][0] == "mission_ack_send",
    )

    check("Accepted ACK", last_ack() == M.MAV_MISSION_ACCEPTED)

    original = coordinator.upload
    original_items = receiver.items

    print("\nEXPERIMENT B: Backend rejection")

    coordinator.reject = True

    upload()

    check("Backend denial reported", last_ack() == M.MAV_MISSION_DENIED)
    check("Previous generation retained", coordinator.generation == 1)
    check("Previous backend upload retained", coordinator.upload is original)
    check("Previous protocol items retained", receiver.items is original_items)
    check("Rejected transaction released", not receiver.receiving)

    coordinator.reject = False

    print("\nEXPERIMENT C: Invalid missions")

    count(1)

    check("Home-only mission rejected", last_ack() == M.MAV_MISSION_INVALID)

    count(501)

    check("Oversized mission rejected", last_ack() == M.MAV_MISSION_NO_SPACE)

    count(2)

    item(
        0, 54.18, 12.09,
        command=M.MAV_CMD_NAV_TAKEOFF,
    )

    check("Unsupported command rejected", last_ack() == M.MAV_MISSION_UNSUPPORTED)

    count(2)
    item(0, 91.0, 12.09)

    check("Invalid latitude rejected", last_ack() == M.MAV_MISSION_INVALID_PARAM5_X)

    check("Invalid missions preserve generation", coordinator.generation == 1)

    print("\nEXPERIMENT D: Sequence and source protection")

    count(3)

    item(1, 54.18015, 12.09)

    check("Out-of-order item discarded", len(receiver.pending) == 0)
    check("Correct sequence requested", recorder.events[-1][1][2] == 0)

    item(0, 54.18, 12.09)

    item(0, 54.18, 12.09)

    check("Duplicate item not appended", len(receiver.pending) == 1)

    count(2, system=254)

    check("Competing source denied", last_ack() == M.MAV_MISSION_DENIED)
    check("Original source retained", receiver.upload_source == (255, 190))

    item(1, 54.18015, 12.09, system=254)

    check("Foreign item ignored", len(receiver.pending) == 1)

    item(1, 54.18015, 12.09)
    item(2, 54.18055, 12.09015)

    check("Original transaction succeeds", coordinator.generation == 2)
    check("Replacement accepted", last_ack() == M.MAV_MISSION_ACCEPTED)

    print("\nEXPERIMENT E: Interrupted upload")

    count(3)
    item(0, 54.18, 12.09)

    now[0] += 4.9

    check("Upload remains active before timeout", not receiver.tick())

    now[0] += 0.2

    check("Upload timeout detected", receiver.tick())
    check("Timeout clears pending upload", not receiver.receiving and not receiver.pending)
    check("Timeout ACK", last_ack() == M.MAV_MISSION_OPERATION_CANCELLED)
    check("Accepted mission preserved", coordinator.generation == 2 and len(receiver.items) == 3)

    item(1, 54.18015, 12.09)

    check("Late item cannot restore upload", not receiver.receiving)

    print("\nEXPERIMENT F: Mission download")

    send(M.MAVLink_mission_request_list_message(42, 1, 0))

    check(
        "Accepted mission count returned",
        recorder.events[-1] == (
            "mission_count_send", (255, 190, 3, 0)
        ),
    )

    send(M.MAVLink_mission_request_int_message(42, 1, 1, 0))

    check(
        "Accepted waypoint returned",
        recorder.events[-1][0] == "mission_item_int_send"
        and recorder.events[-1][1][2] == 1,
    )

    send(M.MAVLink_mission_request_int_message(42, 1, 99, 0))

    check("Invalid download sequence rejected", last_ack() == M.MAV_MISSION_INVALID_SEQUENCE)

    print("\nEXPERIMENT G: Transactional clearing")

    coordinator.reject = True

    send(M.MAVLink_mission_clear_all_message(42, 1, 0))

    check("Clear rejection acknowledged", last_ack() == M.MAV_MISSION_DENIED)
    check("Rejected clear preserves mission", len(receiver.items) == 3)

    coordinator.reject = False

    send(M.MAVLink_mission_clear_all_message(42, 1, 0))

    check("Clear accepted", last_ack() == M.MAV_MISSION_ACCEPTED)
    check("Backend mission cleared", coordinator.upload is None)
    check("Protocol mission cleared", not receiver.items and not receiver.waypoints)

    check(
        "Backend clear precedes ACK",
        recorder.events[-2][0] == "clear",
    )

    print("\nEXPERIMENT H: Address filtering")

    generation = coordinator.generation
    event_count = len(recorder.events)

    count(3, target=99)

    check("Foreign target ignored", not receiver.receiving)
    check("Foreign target produces no response", len(recorder.events) == event_count)
    check("Foreign target preserves generation", coordinator.generation == generation)

    print(
        f"\nADVANCED PROTOCOL CHECKS PASSED: "
        f"{sum(checks)} / {len(checks)}"
    )

    return 0 if all(checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())
