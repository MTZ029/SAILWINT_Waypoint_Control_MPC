"""Combined generation, lifecycle and transport failure tests."""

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
        self.failures_remaining = 0
        self.raise_next = False
        self.fail_close = False
        self.closed = False
        self.close_calls = 0

    def publish(self, state, frame):

        if self.raise_next:

            self.raise_next = False
            raise OSError("Injected transport failure")

        if self.failures_remaining:

            self.failures_remaining -= 1
            return False

        self.packets.append(deepcopy(state))
        return True

    def close(self):

        self.close_calls += 1

        if self.fail_close:

            self.fail_close = False
            raise OSError("Injected closure failure")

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
        "Initial mission published",
    )

    check(visible(transport), "Initial route visible")

    return publisher, transport, clock


def accounting(publisher):

    d = publisher.get_diagnostics()

    check(
        d["attempts"] == d["published"] + d["failures"],
        "Publication accounting invariant",
    )


group("Terminal state during failed generation boundary")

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

        t.failures_remaining = 1

        check(
            p.update(inactive(status), 8) == "FAILED",
            f"{status}: boundary failure reported",
        )

        check(
            p.generation == 7,
            f"{status}: old committed generation retained",
        )

        check(
            p.highest_generation == 8,
            f"{status}: new generation observed",
        )

        check(
            p.terminal_generation == 8,
            f"{status}: terminal generation latched",
        )

        check(
            p.pending_terminal_clear,
            f"{status}: pending clear retained",
        )

        check(
            visible(t),
            f"{status}: old route remains after failed send",
        )

        count = len(t.packets)

        check(
            p.update(state, 7, origin) == "STALE",
            f"{status}: older generation rejected",
        )

        check(
            len(t.packets) == count,
            f"{status}: older route not transmitted",
        )

        check(
            p.update(state, 8, new_origin) == "STALE",
            f"{status}: terminal active replay rejected",
        )

        check(
            not visible(t),
            f"{status}: recovery clears previous route",
        )

        check(
            p.generation == 8,
            f"{status}: terminal generation committed",
        )

        check(
            not p.pending_terminal_clear,
            f"{status}: pending clear resolved",
        )

        check(
            t.packets[-1]["status"] == status,
            f"{status}: terminal status preserved",
        )

        accounting(p)

    finally:
        p.close()


group("Repeated combined boundary and terminal failures")

p, t, c = rig()

try:

    t.failures_remaining = 4

    check(
        p.update(inactive("ABORTED"), 8) == "FAILED",
        "Initial combined failure",
    )

    for i in range(3):

        c.now += 0.1

        check(
            p.update(state, 8, new_origin) == "FAILED",
            f"Retry {i + 1}: clear fails",
        )

        check(
            p.pending_terminal_clear,
            f"Retry {i + 1}: clear remains pending",
        )

        check(
            len(t.packets) == 1,
            f"Retry {i + 1}: no obsolete route sent",
        )

    check(
        p.update(state, 8, new_origin) == "STALE",
        "Recovered transport rejects active route",
    )

    check(not visible(t), "Recovered transport clears route")

    check(p.generation == 8, "Generation 8 committed")

    accounting(p)

finally:
    p.close()


group("Boundary succeeds but terminal packet fails")

p, t, c = rig()

try:

    original_publish = t.publish

    def fail_terminal(packet, frame):

        if packet["status"] == "ABORTED":

            t.publish = original_publish
            return False

        return original_publish(packet, frame)

    t.publish = fail_terminal

    check(
        p.update(inactive("ABORTED"), 8) == "FAILED",
        "Terminal send failure reported",
    )

    check(
        p.generation == 8,
        "Boundary generation already committed",
    )

    check(
        not visible(t),
        "Successful boundary already hides old route",
    )

    check(
        p.pending_terminal_clear,
        "Terminal packet retry remains pending",
    )

    check(
        p.update(state, 8, new_origin) == "STALE",
        "Active replay triggers terminal retry",
    )

    check(
        t.packets[-1]["status"] == "ABORTED",
        "Terminal status transmitted on retry",
    )

    accounting(p)

finally:
    p.close()


group("Transport exception at generation boundary")

p, t, c = rig()

try:

    t.raise_next = True

    check(
        p.update(inactive("SUCCESS"), 8) == "FAILED",
        "Boundary exception contained",
    )

    check(
        p.pending_terminal_clear,
        "Exception preserves pending clear",
    )

    check(
        p.get_diagnostics()["transport_exceptions"] == 1,
        "Transport exception counted",
    )

    check(
        p.update(state, 8, new_origin) == "STALE",
        "Active replay rejected after exception",
    )

    check(not visible(t), "Route cleared after recovery")

    accounting(p)

finally:
    p.close()


group("New mission supersedes pending terminal generation")

p, t, c = rig()

try:

    t.failures_remaining = 1

    check(
        p.update(inactive("FAILED"), 8) == "FAILED",
        "Generation 8 terminal clear fails",
    )

    check(
        p.update(state, 9, new_origin) == "PUBLISHED",
        "Generation 9 supersedes generation 8",
    )

    check(
        p.generation == 9,
        "Latest generation committed",
    )

    check(
        p.highest_generation == 9,
        "Latest watermark retained",
    )

    check(
        p.terminal_generation is None,
        "Previous terminal latch reset",
    )

    check(
        not p.pending_terminal_clear,
        "Previous pending clear resolved by replacement",
    )

    check(
        not t.packets[-2].get("targets"),
        "Boundary clear precedes new active route",
    )

    check(visible(t), "New mission visible")

    for generation in (7, 8):

        check(
            p.update(state, generation, origin) == "STALE",
            f"Generation {generation} remains rejected",
        )

    accounting(p)

finally:
    p.close()


group("Closure exception and explicit retry")

p, t, c = rig()

t.fail_close = True

caught = False

try:

    p.close()

except OSError:

    caught = True

check(caught, "Closure exception observable to caller")

check(
    not p.closed,
    "Failed closure not falsely marked successful",
)

check(
    not t.closed,
    "Transport remains available for closure retry",
)

p.close()

check(p.closed, "Publisher closed after retry")

check(t.closed, "Transport released after retry")

check(t.close_calls == 2, "Exactly two closure attempts")

p.close()

check(t.close_calls == 2, "Successful closure idempotent")

check(
    p.update(state, 7, origin) == "CLOSED",
    "Closed publisher rejects further updates",
)

accounting(p)

check(groups == 6, "All six experiment groups executed")


summary = {
    "stage": "F5.5B2",
    "experiment_groups": groups,
    "passed_assertions": passed,
    "controlled_transport": True,
    "numerical_simulations": 0,
    "actual_qgc_tested": False,
    "closure_retry_tested": True,
    "service_shutdown_retry_tested": False,
}

output = Path(
    os.environ["SAILWINT_COMBINED_EVIDENCE"]
)

(output / "combined_metrics.json").write_text(
    json.dumps(summary, indent=2),
    encoding="utf-8",
)

print("\n========== COMBINED METRICS ==========")
print(json.dumps(summary, indent=2))

print(f"\nEXPERIMENT GROUPS: {groups} / 6")
print(f"PASSED: {passed} / {passed}")
