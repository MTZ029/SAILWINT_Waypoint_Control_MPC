"""Focused communication-to-route-publisher integration tests."""

import json
import os

from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

from advanced_qgc_communication import AdvancedCommunication


passed = 0
groups = 0


def check(condition, label):

    global passed

    if not condition:
        raise AssertionError(label)

    passed += 1

    print(f"PASS | {label}", flush=True)


def group(label):

    global groups

    groups += 1

    print(f"\nEXPERIMENT {groups} | {label}")


class Connection:

    def __init__(self):
        self.closed = False

    def recv_match(self, blocking=False):
        return None

    def close(self):
        self.closed = True


class Receiver:

    receiving = False

    def tick(self):
        return False

    def handle_message(self, message):
        return False


class Coordinator:

    def __init__(self):

        self.generation = 7
        self.backend_generation = 7

        self.status = "RUNNING"

        self.upload = SimpleNamespace(
            config=SimpleNamespace(
                origin=(54.18, 12.09)
            )
        )

        self.state = {
            "simulation_only": True,
            "status": "RUNNING",
            "mission_version": 1,
            "route_activations": 0,
            "waypoint_index": 0,
            "waypoint_count": 2,
            "time_s": 0.0,
            "vessel": {"x": 0.0, "y": 0.0},
            "remaining_route": (
                (0.0, 16.0),
                (9.0, 61.0),
            ),
        }

        self.close_requested = False
        self.ticks = 0

    def tick(self):

        self.ticks += 1

        if self.close_requested:
            self.status = "CLOSED"

        return self.status

    def get_state(self):
        return deepcopy(self.state)

    def close(self):
        self.close_requested = True


class Publisher:

    def __init__(self):

        self.calls = []
        self.close_calls = 0
        self.closed = False
        self.result = "PUBLISHED"
        self.raise_next = False

    def update(self, snapshot, generation, origin):

        if self.raise_next:

            self.raise_next = False

            raise RuntimeError(
                "Injected visualization exception"
            )

        self.calls.append((
            deepcopy(snapshot),
            generation,
            origin,
        ))

        return self.result

    def close(self):

        self.close_calls += 1
        self.closed = True


def rig(enabled=True):

    connection = Connection()
    receiver = Receiver()
    coordinator = Coordinator()
    publisher = Publisher()

    service = AdvancedCommunication(
        connection,
        receiver,
        coordinator,
        route_publisher=publisher if enabled else None,
    )

    return service, coordinator, publisher, connection


def latest(publisher):
    return publisher.calls[-1]


group("Optional publisher preserves legacy behavior")

service, coordinator, publisher, connection = rig(False)

check(service.step() == "RUNNING", "Legacy iteration succeeds")

check(publisher.calls == [], "No optional publication")

check(
    not service.get_diagnostics()["route_publisher_enabled"],
    "Publisher disabled in diagnostics",
)

check(service.shutdown(), "Legacy shutdown succeeds")

check(connection.closed, "Legacy connection released")

check(publisher.close_calls == 0, "Unowned publisher untouched")


group("Authoritative mission identity and origin")

service, coordinator, publisher, connection = rig()

before = deepcopy(coordinator.state)

check(service.step() == "RUNNING", "Active iteration succeeds")

snapshot, generation, origin = latest(publisher)

check(snapshot == before, "Correct numerical snapshot supplied")

check(generation == 7, "Authoritative generation supplied")

check(origin == (54.18, 12.09), "Uploaded mission origin supplied")

check(coordinator.state == before, "Numerical state unchanged")

check(
    service.get_diagnostics()["route_updates"] == 1,
    "Route update recorded",
)


group("Mission generation mismatch")

coordinator.generation = 8

service.step()

snapshot, generation, origin = latest(publisher)

check(generation == 8, "Current generation retained")

check(snapshot["status"] == "REPLACING", "Replacement clears route")

check("remaining_route" not in snapshot, "Old geometry excluded")

check(origin is None, "Old origin not forwarded")

check(
    coordinator.state == before,
    "Obsolete numerical snapshot unchanged",
)


group("Replacement mission becomes active")

coordinator.backend_generation = 8

coordinator.upload.config.origin = (54.20, 12.10)

coordinator.state["mission_version"] = 1

service.step()

snapshot, generation, origin = latest(publisher)

check(snapshot["status"] == "RUNNING", "New route eligible")

check(generation == 8, "New mission identity")

check(origin == (54.20, 12.10), "New mission origin")


group("Inactive mission states")

for status in (
    "IDLE",
    "PREPARING",
    "READY",
    "STARTING",
    "REPLACING",
    "CLEARING",
    "RETIRING",
):

    coordinator.status = status

    service.step()

    snapshot, _, origin = latest(publisher)

    check(
        snapshot["status"] == status,
        f"{status}: correct lifecycle",
    )

    check(
        "remaining_route" not in snapshot,
        f"{status}: stale route excluded",
    )

    check(origin is None, f"{status}: no origin required")


group("PAUSE and RESUME")

coordinator.status = "PAUSED"
coordinator.state["status"] = "PAUSED"

service.step()

snapshot, _, _ = latest(publisher)

check(snapshot["status"] == "PAUSED", "PAUSE forwarded")

check(
    snapshot["remaining_route"]
    == coordinator.state["remaining_route"],
    "Paused route retained",
)

coordinator.status = "RUNNING"
coordinator.state["status"] = "RUNNING"

service.step()

snapshot, _, _ = latest(publisher)

check(snapshot["status"] == "RUNNING", "RESUME forwarded")


group("Inconsistent lifecycle snapshot")

coordinator.status = "PAUSED"
coordinator.state["status"] = "RUNNING"

service.step()

snapshot, _, _ = latest(publisher)

check(snapshot["status"] == "IDLE", "Inconsistent state hidden")

check(
    "remaining_route" not in snapshot,
    "Inconsistent geometry excluded",
)

coordinator.status = "RUNNING"


group("Terminal lifecycle protection")

for index, status in enumerate((
    "SUCCESS", "FAILED", "ABORTED", "ERROR"
), 9):

    coordinator.generation = index
    coordinator.backend_generation = index
    coordinator.status = status

    service.step()

    snapshot, _, _ = latest(publisher)

    check(
        snapshot["status"] == status,
        f"{status}: terminal state forwarded",
    )

    check(
        "remaining_route" not in snapshot,
        f"{status}: geometry cleared",
    )

    coordinator.status = "RUNNING"
    coordinator.state["status"] = "RUNNING"

    service.step()

    snapshot, _, _ = latest(publisher)

    check(
        snapshot["status"] == "IDLE",
        f"{status}: same-generation resurrection prevented",
    )


group("Terminal cached state protection")

coordinator.generation = 20
coordinator.backend_generation = 20
coordinator.status = "RUNNING"
coordinator.state["status"] = "SUCCESS"

service.step()

snapshot, _, _ = latest(publisher)

check(
    snapshot["status"] == "SUCCESS",
    "Cached terminal state takes precedence",
)

check(
    "remaining_route" not in snapshot,
    "Cached terminal geometry excluded",
)

coordinator.state["status"] = "RUNNING"

service.step()

check(
    latest(publisher)[0]["status"] == "IDLE",
    "Cached terminal latch prevents resurrection",
)


group("Visualization failure isolation")

coordinator.generation = 21
coordinator.backend_generation = 21

for result in ("FAILED", "INVALID", "STALE", "CLOSED"):

    publisher.result = result

    check(
        service.step() == "RUNNING",
        f"{result}: numerical service continues",
    )

    check(
        not service.closing,
        f"{result}: no unnecessary mission shutdown",
    )

publisher.result = "PUBLISHED"
publisher.raise_next = True

check(
    service.step() == "RUNNING",
    "Publisher exception isolated",
)

check(
    service.get_diagnostics()["route_errors"] == 5,
    "Five visualization errors recorded",
)

check(
    not coordinator.close_requested,
    "Numerical backend not stopped by visualization fault",
)

service.step()

check(
    service.get_diagnostics()["route_last_result"] == "PUBLISHED",
    "Publication resumes after injected failure",
)


group("Mission clearing")

coordinator.generation = 22
coordinator.upload = None

service.step()

snapshot, generation, origin = latest(publisher)

check(snapshot["status"] == "IDLE", "No uploaded mission clears route")

check(generation == 22, "Clearing uses current generation")

check(origin is None, "No stale mission origin")


group("Shutdown and resource ownership")

service.request_shutdown()

check(publisher.closed, "Publisher closed on shutdown request")

check(publisher.close_calls == 1, "Publisher closed exactly once")

check(coordinator.close_requested, "Backend shutdown requested")

calls = len(publisher.calls)

check(service.step() == "CLOSED", "Backend closure completed")

check(service.closed, "Communication service closed")

check(connection.closed, "MAVLink connection released")

check(
    len(publisher.calls) == calls,
    "No publication after publisher closure",
)

check(service.shutdown(), "Repeated shutdown succeeds")

check(publisher.close_calls == 1, "Shutdown idempotent")

check(
    service.get_diagnostics()["route_publisher_closed"],
    "Publisher closure recorded",
)

check(groups == 12, "All twelve groups executed")


summary = {
    "stage": "F5.4B2",
    "experiment_groups": groups,
    "passed_assertions": passed,
    "controlled_dependencies": True,
    "genuine_udp_tested": False,
    "actual_mpc_tested": False,
    "actual_qgc_tested": False,
}

output = Path(
    os.environ["SAILWINT_ROUTE_INTEGRATION_EVIDENCE"]
)

(output / "integration_metrics.json").write_text(
    json.dumps(summary, indent=2),
    encoding="utf-8",
)

print("\n========== INTEGRATION METRICS ==========")
print(json.dumps(summary, indent=2))

print(f"\nEXPERIMENT GROUPS: {groups} / 12")
print(f"PASSED: {passed} / {passed}")
