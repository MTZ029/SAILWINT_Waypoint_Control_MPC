"""Regression coverage for route lifecycle hardening."""

import json
import os

from copy import deepcopy
from pathlib import Path

from advanced_route_publisher import AdvancedRoutePublisher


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


class Clock:

    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


class Transport:

    def __init__(self):

        self.packets = []
        self.fail_next = False
        self.raise_next = False
        self.closed = False
        self.close_calls = 0

    def publish(self, state, frame):

        if self.raise_next:

            self.raise_next = False

            raise OSError(
                "Injected transport exception"
            )

        if self.fail_next:

            self.fail_next = False
            return False

        self.packets.append(deepcopy(state))
        return True

    def close(self):

        self.close_calls += 1
        self.closed = True


origin = (54.18, 12.09)
new_origin = (54.20, 12.10)

state = {
    "simulation_only": True,
    "status": "RUNNING",
    "mission_version": 1,
    "route_activations": 0,
    "waypoint_index": 0,
    "waypoint_count": 2,
    "time_s": 10.0,
    "vessel": {"x": 0.0, "y": 5.0},
    "remaining_route": [
        [0.0, 16.0],
        [9.0, 61.0],
    ],
}


def inactive(status):

    return {
        "simulation_only": True,
        "status": status,
    }


def visible(transport):

    return bool(
        transport.packets
        and transport.packets[-1].get("targets")
    )


def rig():

    clock = Clock()
    transport = Transport()

    publisher = AdvancedRoutePublisher(
        clock=clock,
        interval=0.5,
        transmitter=transport,
    )

    check(
        publisher.update(state, 7, origin) == "PUBLISHED",
        "Initial route published",
    )

    check(visible(transport), "Initial route visible")

    return publisher, transport, clock


def accounting(publisher):

    d = publisher.get_diagnostics()

    check(
        d["attempts"] == d["published"] + d["failures"],
        "Publication accounting invariant",
    )


group("Terminal state resurrection protection")

for status in (
    "ABORTED",
    "SUCCESS",
    "FAILED",
    "ERROR",
    "CLOSING",
    "CLOSED",
):

    p, t, c = rig()

    try:

        check(
            p.update(inactive(status), 7) == "PUBLISHED",
            f"{status}: terminal clear published",
        )

        check(
            not visible(t),
            f"{status}: route hidden",
        )

        check(
            p.terminal_generation == 7,
            f"{status}: terminal generation latched",
        )

        for active in ("RUNNING", "PAUSED"):

            replay = deepcopy(state)
            replay["status"] = active

            c.now += 1.0

            count = len(t.packets)

            check(
                p.update(replay, 7, origin) == "STALE",
                f"{status}: {active} replay rejected",
            )

            check(
                len(t.packets) == count,
                f"{status}: no stale packet transmitted",
            )

            check(
                not visible(t),
                f"{status}: route remains cleared",
            )

        accounting(p)

    finally:
        p.close()


group("Failed terminal clear and active replay")

p, t, c = rig()

try:

    t.fail_next = True

    check(
        p.update(inactive("ABORTED"), 7) == "FAILED",
        "Terminal clear failure reported",
    )

    check(
        p.pending_terminal_clear,
        "Terminal clear retry pending",
    )

    check(
        p.terminal_generation == 7,
        "Terminal latch survives failed send",
    )

    check(
        visible(t),
        "Old display remains until successful clear",
    )

    c.now += 0.1

    check(
        p.update(state, 7, origin) == "STALE",
        "Active replay rejected",
    )

    check(
        not visible(t),
        "Replay triggers pending clear only",
    )

    check(
        not p.pending_terminal_clear,
        "Successful retry resolves pending clear",
    )

    check(
        t.packets[-1]["status"] == "ABORTED",
        "Original terminal status retained",
    )

    accounting(p)

finally:
    p.close()


group("Repeated terminal clearing failures")

p, t, c = rig()

try:

    t.fail_next = True

    check(
        p.update(inactive("FAILED"), 7) == "FAILED",
        "Initial terminal clear fails",
    )

    for i in range(3):

        t.fail_next = True
        c.now += 0.1

        check(
            p.update(state, 7, origin) == "FAILED",
            f"Retry {i + 1}: clear failure reported",
        )

        check(
            p.pending_terminal_clear,
            f"Retry {i + 1}: clear remains pending",
        )

        check(
            len(t.packets) == 1,
            f"Retry {i + 1}: no stale route transmitted",
        )

    check(
        p.update(state, 7, origin) == "STALE",
        "Recovered transport rejects active replay",
    )

    check(
        not visible(t),
        "Recovered transport clears display",
    )

    check(
        not p.pending_terminal_clear,
        "Pending clear resolved",
    )

    accounting(p)

finally:
    p.close()


group("Failed generation boundary")

p, t, c = rig()

try:

    t.fail_next = True

    check(
        p.update(state, 8, new_origin) == "FAILED",
        "Generation boundary failure reported",
    )

    check(
        p.generation == 7,
        "Committed generation unchanged",
    )

    check(
        p.highest_generation == 8,
        "Observed generation advances",
    )

    c.now += 1.0

    count = len(t.packets)

    check(
        p.update(state, 7, origin) == "STALE",
        "Old mission rejected after failed boundary",
    )

    check(
        len(t.packets) == count,
        "No obsolete generation packet",
    )

    check(
        p.update(state, 8, new_origin) == "PUBLISHED",
        "New mission retries successfully",
    )

    check(
        p.generation == 8,
        "New generation committed",
    )

    check(
        not t.packets[-2].get("targets"),
        "Boundary clear precedes new route",
    )

    check(
        visible(t),
        "New route visible",
    )

    accounting(p)

finally:
    p.close()


group("Multiple generation advances")

p, t, c = rig()

try:

    t.fail_next = True

    check(
        p.update(state, 8, new_origin) == "FAILED",
        "Generation 8 boundary fails",
    )

    t.fail_next = True

    check(
        p.update(state, 9, new_origin) == "FAILED",
        "Generation 9 boundary fails",
    )

    check(
        p.highest_generation == 9,
        "Highest generation retained",
    )

    for generation in (7, 8):

        check(
            p.update(state, generation, origin) == "STALE",
            f"Generation {generation} rejected",
        )

    check(
        p.update(state, 9, new_origin) == "PUBLISHED",
        "Latest generation succeeds",
    )

    check(
        p.generation == 9,
        "Latest generation committed",
    )

    accounting(p)

finally:
    p.close()


group("Periodic send failure retry")

p, t, c = rig()

try:

    moving = deepcopy(state)

    moving["time_s"] = 10.5
    moving["vessel"]["y"] = 5.5

    c.now += 0.51

    t.fail_next = True

    check(
        p.update(moving, 7, origin) == "FAILED",
        "Periodic send fails",
    )

    c.now += 0.01

    check(
        p.update(moving, 7, origin) == "PUBLISHED",
        "Immediate periodic retry succeeds",
    )

    check(
        p.last_published.time_s == 10.5,
        "Latest simulation time published",
    )

    accounting(p)

finally:
    p.close()


group("Transport exception containment")

p, t, c = rig()

try:

    c.now += 1.0
    t.raise_next = True

    check(
        p.update(state, 7, origin) == "FAILED",
        "Transport exception contained",
    )

    d = p.get_diagnostics()

    check(
        d["transport_exceptions"] == 1,
        "Exception counted",
    )

    check(
        "OSError" in d["last_transport_error"],
        "Exception details recorded",
    )

    check(
        d["failures"] == 1,
        "Exception counted as failed send",
    )

    check(
        p.update(state, 7, origin) == "PUBLISHED",
        "Transport recovers",
    )

    accounting(p)

finally:
    p.close()


group("Exception during terminal clear")

p, t, c = rig()

try:

    t.raise_next = True

    check(
        p.update(inactive("SUCCESS"), 7) == "FAILED",
        "Terminal transport exception contained",
    )

    check(
        p.pending_terminal_clear,
        "Clear remains pending",
    )

    check(
        p.update(state, 7, origin) == "STALE",
        "Obsolete route rejected during recovery",
    )

    check(
        not visible(t),
        "Recovery clears terminal route",
    )

    accounting(p)

finally:
    p.close()


group("Legitimate replacement after termination")

p, t, c = rig()

try:

    check(
        p.update(inactive("SUCCESS"), 7) == "PUBLISHED",
        "Previous mission terminated",
    )

    check(
        p.update(state, 8, new_origin) == "PUBLISHED",
        "New mission allowed",
    )

    check(
        p.terminal_generation is None,
        "Terminal latch reset for new generation",
    )

    check(
        p.highest_generation == 8,
        "New observed generation",
    )

    check(visible(t), "New mission visible")

    check(
        p.update(state, 7, origin) == "STALE",
        "Terminated old generation rejected",
    )

    accounting(p)

finally:
    p.close()


group("Invalid future generation cannot poison watermark")

p, t, c = rig()

try:

    invalid = deepcopy(state)

    invalid["simulation_only"] = False

    check(
        p.update(invalid, 999, origin) == "INVALID",
        "Invalid future snapshot rejected",
    )

    check(
        p.highest_generation == 7,
        "Watermark not poisoned",
    )

    check(
        p.update(state, 999, None) == "INVALID",
        "Missing future origin rejected",
    )

    check(
        p.highest_generation == 7,
        "Invalid origin does not advance watermark",
    )

    c.now += 1.0

    check(
        p.update(state, 7, origin) == "PUBLISHED",
        "Current mission continues",
    )

    accounting(p)

finally:
    p.close()


group("Legitimate equal-time PAUSE and RESUME")

p, t, c = rig()

try:

    paused = deepcopy(state)
    paused["status"] = "PAUSED"

    check(
        p.update(paused, 7, origin) == "PUBLISHED",
        "Equal-time PAUSE allowed",
    )

    check(
        p.update(state, 7, origin) == "PUBLISHED",
        "Equal-time RESUME allowed",
    )

    check(
        p.terminal_generation is None,
        "PAUSE does not set terminal latch",
    )

    accounting(p)

finally:
    p.close()


group("Resource ownership and closure")

p, t, c = rig()

p.close()

check(p.closed, "Publisher closed")

check(t.closed, "Transport closed")

check(t.close_calls == 1, "Transport closed once")

p.close()

check(t.close_calls == 1, "Repeated close idempotent")

check(
    p.update(state, 7, origin) == "CLOSED",
    "Closed publisher rejects updates",
)

accounting(p)

check(groups == 12, "All twelve groups executed")


summary = {
    "stage": "F5.5B1",
    "experiment_groups": groups,
    "passed_assertions": passed,
    "controlled_transport": True,
    "numerical_simulations": 0,
    "actual_qgc_tested": False,
    "equal_time_ordering_requires_coordinator": True,
}

output = Path(
    os.environ["SAILWINT_LIFECYCLE_EVIDENCE"]
)

(output / "lifecycle_metrics.json").write_text(
    json.dumps(summary, indent=2),
    encoding="utf-8",
)

print("\n========== LIFECYCLE METRICS ==========")
print(json.dumps(summary, indent=2))

print(f"\nEXPERIMENT GROUPS: {groups} / 12")
print(f"PASSED: {passed} / {passed}")
