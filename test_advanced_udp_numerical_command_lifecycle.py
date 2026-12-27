import time
import math
import json
import multiprocessing as mp

from statistics import mean

import test_advanced_udp_commands as base

from test_advanced_udp_numerical_commands import (
    NumericalRig,
    physical,
    child_pids,
    save,
)

M = base.M

ARM = base.ARM
START = base.START
PAUSE = base.PAUSE
ABORT = base.ABORT

ACCEPTED = base.ACCEPTED
DENIED = base.DENIED
PROGRESS = base.PROGRESS

check = base.check
group = base.group


def snapshot(r):

    state = r.coordinator.get_state()

    check(
        state["simulation_only"] is True,
        "Snapshot remains simulation-only",
    )

    return physical(state)


def command(r, name, command_id, p1, expected):

    started = time.monotonic()

    submitted = r.handler.manager.submitted
    completed = r.handler.manager.completed

    r.send(command_id, p1)

    r.ack(command_id, PROGRESS)

    interim = time.monotonic() - started

    r.ack(command_id, ACCEPTED)

    final = time.monotonic() - started

    r.wait(
        lambda: (
            r.coordinator.status == expected
            and r.handler.pending_count == 0
        ),
        name + " completion",
        timeout=10.0,
    )

    check(
        r.coordinator.get_state()["status"] == expected,
        name + " confirmed by numerical snapshot",
    )

    check(
        r.handler.manager.submitted == submitted + 1,
        name + " submitted exactly once",
    )

    check(
        r.handler.manager.completed == completed + 1,
        name + " completed exactly once",
    )

    check(
        final >= interim,
        name + " final ACK follows interim ACK",
    )

    metrics = {
        "command": name,
        "interim_ack_ms": interim * 1000,
        "final_ack_ms": final * 1000,
        "confirmed_state": expected,
    }

    print(
        "COMMAND METRICS:",
        json.dumps(metrics),
    )

    return metrics


def frozen_equal(a, b):

    keys = (
        "time_s",
        "x",
        "y",
        "heading",
        "energy_wh",
        "soc_percent",
        "battery_gain_wh",
        "waypoint_index",
        "waypoint_count",
    )

    return all(
        a[key] == b[key]
        for key in keys
    )


def observe_frozen(
    r,
    expected,
    duration,
    timeline,
    origin,
):

    initial = snapshot(r)

    check(
        initial["status"] == expected,
        expected + " initial observation state",
    )

    started = time.monotonic()

    deadline = started + duration

    samples = []

    probe_latencies = []

    next_probe = started

    while time.monotonic() < deadline:

        r.pump()

        state = physical(
            r.coordinator.get_state()
        )

        if state["status"] != expected:

            raise AssertionError(
                "Unexpected state: " + str(state)
            )

        if not frozen_equal(initial, state):

            raise AssertionError(
                "Frozen numerical state changed: "
                + str(initial)
                + " -> "
                + str(state)
            )

        samples.append(state)

        timeline.append({
            "wall_time_s": (
                time.monotonic() - origin
            ),
            **state,
        })

        if time.monotonic() >= next_probe:

            probe_started = time.monotonic()

            r.send(START, foreign=True)

            r.ack(
                START,
                DENIED,
                foreign=True,
            )

            probe_latencies.append(
                (
                    time.monotonic()
                    - probe_started
                ) * 1000
            )

            next_probe = (
                time.monotonic() + .2
            )

        time.sleep(.02)

    final = snapshot(r)

    check(
        final["status"] == expected,
        expected + " final observation state",
    )

    check(
        frozen_equal(initial, final),
        expected + " physical state remains frozen",
    )

    check(
        len(samples) >= 10,
        expected + " multiple observations collected",
    )

    check(
        len(probe_latencies) >= 3,
        expected + " genuine UDP probes acknowledged",
    )

    check(
        not r.service.closing,
        expected + " communication remains available",
    )

    metrics = {
        "status": expected,
        "wall_duration_s": (
            time.monotonic() - started
        ),
        "simulation_time_change_s": (
            final["time_s"] - initial["time_s"]
        ),
        "position_change_m": math.hypot(
            final["x"] - initial["x"],
            final["y"] - initial["y"],
        ),
        "energy_change_wh": (
            final["energy_wh"]
            - initial["energy_wh"]
        ),
        "observations": len(samples),
        "udp_probe_count": len(probe_latencies),
        "udp_probe_mean_ms": mean(
            probe_latencies
        ),
        "udp_probe_max_ms": max(
            probe_latencies
        ),
    }

    print(
        "FROZEN STATE METRICS:",
        json.dumps(metrics, indent=2),
    )

    return initial, final, metrics


def advance(
    r,
    duration,
    timeline,
    origin,
):

    initial = snapshot(r)

    check(
        initial["status"] == "RUNNING",
        "Numerical execution initially running",
    )

    target = initial["time_s"] + duration

    deadline = time.monotonic() + 15.0

    previous_time = initial["time_s"]

    samples = [initial]

    while time.monotonic() < deadline:

        r.pump()

        state = physical(
            r.coordinator.get_state()
        )

        if state["status"] != "RUNNING":

            raise AssertionError(
                "Unexpected execution state: "
                + str(state)
            )

        if state["time_s"] < previous_time:

            raise AssertionError(
                "Simulation clock moved backwards"
            )

        if state["time_s"] > previous_time:

            samples.append(state)

            timeline.append({
                "wall_time_s": (
                    time.monotonic() - origin
                ),
                **state,
            })

            previous_time = state["time_s"]

        if state["time_s"] >= target - 1e-8:

            break

        time.sleep(.005)

    final = samples[-1]

    displacement = math.hypot(
        final["x"] - initial["x"],
        final["y"] - initial["y"],
    )

    check(
        final["time_s"] >= target - 1e-8,
        "Requested simulation advancement achieved",
    )

    check(
        displacement > .01,
        "Numerical vessel displacement confirmed",
    )

    check(
        len(samples) >= 5,
        "Multiple advancing numerical states",
    )

    check(
        any(
            abs(
                s["energy_wh"]
                - initial["energy_wh"]
            ) > 1e-9
            for s in samples[1:]
        ),
        "Battery energy evolves during execution",
    )

    check(
        all(
            0 <= s["soc_percent"] <= 100
            and s["energy_wh"] >= 0
            for s in samples
        ),
        "Battery quantities remain physically bounded",
    )

    check(
        all(
            math.isfinite(s[key])
            for s in samples
            for key in (
                "time_s",
                "x",
                "y",
                "heading",
                "energy_wh",
                "soc_percent",
                "speed_mps",
            )
        ),
        "Numerical quantities remain finite",
    )

    metrics = {
        "simulation_time_change_s": (
            final["time_s"] - initial["time_s"]
        ),
        "displacement_m": displacement,
        "energy_change_wh": (
            final["energy_wh"]
            - initial["energy_wh"]
        ),
        "observations": len(samples),
    }

    print(
        "ADVANCEMENT METRICS:",
        json.dumps(metrics, indent=2),
    )

    return initial, final, metrics


def replay(r, command_id, p1, expected):

    submitted = r.handler.manager.submitted

    hits = r.handler.manager.replay_hits

    r.send(
        command_id,
        p1,
        confirmation=1,
    )

    r.ack(command_id, ACCEPTED)

    check(
        r.handler.manager.replay_hits == hits + 1,
        "Completed command replay recognized",
    )

    check(
        r.handler.manager.submitted == submitted,
        "Replay does not dispatch another operation",
    )

    check(
        r.coordinator.status == expected,
        "Replay preserves mission state",
    )


def main():

    baseline = base.resources()

    timeline = []
    command_metrics = []
    results = {}

    with NumericalRig() as r:

        group("A: Numerical mission preparation")

        r.phase = "PREPARATION"

        started = time.monotonic()

        r.upload()

        results["preparation_seconds"] = (
            time.monotonic() - started
        )

        check(
            len(r.preparation_children) >= 1,
            "Actual preparation child observed",
        )

        check(
            not (
                r.preparation_children
                & child_pids()
            ),
            "Preparation process released",
        )

        check(
            r.coordinator.status == "READY",
            "Actual numerical mission ready",
        )

        generation = r.coordinator.generation

        group("B: Genuine ARM and START")

        r.authorize()

        r.phase = "EXECUTION"

        origin = time.monotonic()

        command_metrics.append(
            command(
                r, "START",
                START, 0, "RUNNING",
            )
        )

        check(
            r.handler.armed,
            "START preserves authorization",
        )

        initial, running, metrics = advance(
            r, 2.0, timeline, origin
        )

        results["initial_execution"] = metrics

        group("C: Genuine numerical PAUSE")

        command_metrics.append(
            command(
                r, "PAUSE",
                PAUSE, 0, "PAUSED",
            )
        )

        check(
            r.handler.armed,
            "PAUSE preserves authorization",
        )

        paused = snapshot(r)

        check(
            paused["time_s"] >= running["time_s"],
            "PAUSE does not reset simulation time",
        )

        replay(
            r, PAUSE, 0, "PAUSED"
        )

        group("D: Frozen numerical state while paused")

        pause_start, pause_end, metrics = (
            observe_frozen(
                r,
                "PAUSED",
                2.0,
                timeline,
                origin,
            )
        )

        results["pause_observation"] = metrics

        check(
            frozen_equal(paused, pause_end),
            "PAUSE and replay preserve physical state",
        )

        check(
            r.handler.armed,
            "Authorization survives paused interval",
        )

        group("E: Genuine numerical RESUME")

        command_metrics.append(
            command(
                r, "RESUME",
                PAUSE, 1, "RUNNING",
            )
        )

        resumed = snapshot(r)

        check(
            resumed["time_s"] >= pause_end["time_s"],
            "RESUME continues previous simulation clock",
        )

        check(
            r.handler.armed,
            "RESUME preserves authorization",
        )

        replay(
            r, PAUSE, 1, "RUNNING"
        )

        group("F: Numerical advancement after RESUME")

        _, running_again, metrics = advance(
            r, 2.0, timeline, origin
        )

        results["resumed_execution"] = metrics

        check(
            running_again["time_s"] >
            pause_end["time_s"],
            "Simulation advances beyond paused state",
        )

        check(
            r.coordinator.generation == generation,
            "RESUME retains original mission generation",
        )

        group("G: Superseded PAUSE retransmission")

        submitted = r.handler.manager.submitted

        r.send(
            PAUSE, 0,
            confirmation=1,
        )

        r.ack(PAUSE, DENIED)

        check(
            r.handler.manager.submitted == submitted,
            "Old PAUSE retry never redispatched",
        )

        check(
            r.coordinator.status == "RUNNING",
            "Old PAUSE cannot interrupt resumed mission",
        )

        group("H: Genuine numerical ABORT")

        command_metrics.append(
            command(
                r, "ABORT",
                ABORT, 1, "ABORTED",
            )
        )

        check(
            not r.handler.armed,
            "ABORT revokes authorization",
        )

        check(
            not r.service.closing,
            "Successful ABORT retains communication",
        )

        aborted = snapshot(r)

        replay(
            r, ABORT, 1, "ABORTED"
        )

        group("I: Numerical execution remains stopped")

        _, abort_end, metrics = observe_frozen(
            r,
            "ABORTED",
            2.0,
            timeline,
            origin,
        )

        results["abort_observation"] = metrics

        check(
            frozen_equal(aborted, abort_end),
            "ABORT permanently stops this mission's advancement",
        )

        submitted = r.handler.manager.submitted

        r.send(START)
        r.ack(START, DENIED)

        check(
            r.handler.manager.submitted == submitted,
            "Aborted mission cannot be restarted directly",
        )

        check(
            r.coordinator.status == "ABORTED",
            "Rejected START preserves aborted state",
        )

        group("J: Final lifecycle consistency")

        check(
            r.handler.manager.submitted == 4,
            "Exactly four numerical operations submitted",
        )

        check(
            r.handler.manager.completed == 4,
            "All four numerical operations completed",
        )

        check(
            r.handler.manager.replay_hits == 3,
            "PAUSE RESUME and ABORT replay hits recorded",
        )

        check(
            r.handler.pending_count == 0,
            "No unresolved command transactions",
        )

        check(
            r.handler.manager.correlation_errors == 0,
            "No command correlation errors",
        )

        check(
            r.service.lifecycle_shutdowns == 0,
            "No unexpected lifecycle shutdown",
        )

        check(
            r.service.command_fault is None,
            "No command fault",
        )

        check(
            r.handler.ack_errors == 0,
            "No ACK transmission exception",
        )

        check(
            r.handler.acks_sent ==
            len(r.received_acks),
            "Every emitted command ACK observed",
        )

        check(
            len(r.execution_children) >= 1,
            "Actual optimization child observed",
        )

        check(
            r.coordinator.generation == generation,
            "Original mission generation preserved",
        )

        results["command_metrics"] = command_metrics

        results["preparation_children"] = sorted(
            r.preparation_children
        )

        results["execution_children"] = sorted(
            r.execution_children
        )

        results["children_before_shutdown"] = sorted(
            child_pids() - r.baseline_children
        )

        results["communication_step_max_ms"] = (
            max(r.step_times) * 1000
        )

        results["communication_step_mean_ms"] = (
            mean(r.step_times) * 1000
        )

        final_state = r.coordinator.get_state()

        save(
            "final_aborted_state.json",
            final_state,
        )

        save(
            "aborted_diagnostics.json",
            r.service.get_diagnostics(),
        )

        save(
            "lifecycle_timeline.json",
            timeline,
        )

        save(
            "lifecycle_metrics.json",
            results,
        )

        print(
            "FINAL LIFECYCLE METRICS:",
            json.dumps(results, indent=2),
        )

        group("K: Confirmed shutdown and resource cleanup")

    deadline = time.monotonic() + 10.0

    current = base.resources()

    while time.monotonic() < deadline:

        current = base.resources()

        if current == baseline:

            break

        time.sleep(.05)

    check(
        current["sockets"] == baseline["sockets"],
        "No additional process-owned network sockets",
    )

    check(
        current["threads"] == baseline["threads"],
        "No additional Python threads",
    )

    check(
        current["children"] == baseline["children"],
        "No additional multiprocessing children",
    )

    check(
        base.groups == 11,
        "All eleven experiment groups executed",
    )

    print("\n========== VALIDATION SUMMARY ==========")

    print(
        f"EXPERIMENT GROUPS: {base.groups} / 11"
    )

    print(
        f"PASSED: {base.checks} / {base.checks}"
    )


if __name__ == "__main__":

    mp.freeze_support()

    main()
