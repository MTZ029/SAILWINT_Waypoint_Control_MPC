
"""SAILWINT Chapter 17.8.2D.1.

Genuine full-load pause/resume validation.
Simulation only.
"""

import time
import multiprocessing

from pathlib import Path
from datetime import datetime

from advanced_vessel_worker import AdvancedVesselWorker

from recoverable_planning_pipeline import (
    RecoverablePlanningPipeline
)

from worker_timeout_policy import (
    WorkerTimeoutParameters
)

from energy_spatial_comparison import (
    common_plan,
    CoupledVessel,
    forecast,
    TARGETS,
    DEADLINE
)

from test_advanced_vessel_worker import physical

from test_advanced_threaded_mission import (
    save_csv,
    save_json
)


results = []


def check(name, condition):

    passed = bool(condition)

    results.append(
        dict(check=name, passed=passed)
    )

    print(
        f"{'PASS' if passed else 'FAIL'} | {name}",
        flush=True
    )


def require(name, condition):

    check(name, condition)

    if not condition:

        raise AssertionError(name)


def wait_state(worker, predicate, timeout=60.0):

    end = time.monotonic() + timeout

    while time.monotonic() < end:

        state = worker.get_state()

        if predicate(state):

            return state

        if state["status"] in (
            "FAILED",
            "ABORTED",
            "CLOSED",
            "SUCCESS"
        ):

            raise RuntimeError(
                f"Unexpected terminal state: {state}"
            )

        time.sleep(0.02)

    raise TimeoutError(
        "Expected worker state not reached"
    )


def command_latency(command):

    start = time.perf_counter()

    command().result(timeout=5.0)

    return (
        time.perf_counter() - start
    ) * 1000.0


def run_tests():

    output = (
        Path("data")
        / "advanced_full_load_pause"
        / datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )
    )

    output.mkdir(
        parents=True,
        exist_ok=False
    )

    print("\n=== INITIAL ROUTE OPTIMIZATION ===\n")

    initial, legs, predicted_wh, solve_s = (
        common_plan("stationary_field")
    )

    vessel = CoupledVessel(
        initial,
        initial_soc=80
    )

    wind = forecast(
        "stationary_field",
        0.0
    )

    print("Initial solve [s]:", solve_s)

    print(
        "Initial predicted energy [Wh]:",
        predicted_wh
    )

    require(
        "Historical mandatory waypoints preserved",
        tuple(
            leg.end
            for leg in legs
            if leg.mandatory
        ) == TARGETS
    )

    optimizer = RecoverablePlanningPipeline(
        parameters=WorkerTimeoutParameters(
            hard_timeout_s=40.0,
            retry_delay_s=2.0,
            maximum_consecutive_recoveries=3
        )
    )

    worker = None
    snapshots = []
    summary = {}

    try:

        worker = AdvancedVesselWorker(
            optimizer,
            interval=30.0,
            latency=15.0,
            threshold_wh=0.05,
            adaptive_latency=True,
            speeds=(0.5, 1.0, 2.0),
            beam_width=3,
            detour_fraction=0.25,
            samples=2,
            horizon=30.0,
            reserve=10.0
        )

        require(
            "Navigation thread ready",
            worker.wait_ready(timeout=5.0)
        )

        worker.start_mission(
            vessel,
            legs,
            wind,
            DEADLINE
        ).result(timeout=5.0)

        require(
            "Mission started",
            worker.get_state()["status"]
            == "RUNNING"
        )

        print("\n=== WAITING FOR GENUINE OPTIMIZATION ===\n")

        pending = wait_state(
            worker,
            lambda s: (
                s["status"] == "RUNNING"
                and s["optimization_pending"]
            ),
            timeout=10.0
        )

        snapshots.append(
            dict(
                phase="INITIAL_PENDING",
                state=pending
            )
        )

        print(
            "Optimization pending at simulation time:",
            pending["time_s"]
        )

        progressed = wait_state(
            worker,
            lambda s: (
                s["optimization_pending"]
                and s["time_s"]
                >= pending["time_s"] + 0.3 - 1e-8
            ),
            timeout=5.0
        )

        check(
            "Physics advances during genuine optimization",
            progressed["time_s"] > pending["time_s"]
        )

        require(
            "Optimization pending immediately before pause",
            worker.get_state()["optimization_pending"]
        )

        print("\n=== OPERATOR PAUSE ===\n")

        pause_ms = command_latency(
            worker.pause
        )

        paused = worker.get_state()

        snapshots.append(
            dict(
                phase="PAUSED",
                state=paused
            )
        )

        print("Pause acknowledgement [ms]:", pause_ms)

        require(
            "Pause command acknowledged",
            paused["status"] == "PAUSED"
        )

        check(
            "Pause increments mission identity",
            paused["mission_version"]
            > pending["mission_version"]
        )

        check(
            "Pause acknowledgement within 100 ms",
            pause_ms <= 100.0
        )

        check(
            "Genuine optimization still pending at pause",
            paused["optimization_pending"]
        )

        frozen = physical(paused)

        frozen_battery = paused["battery"]

        activation_count = paused["route_activations"]

        events_at_pause = worker.get_diagnostics()[
            "events"
        ]

        submitted_at_pause = [
            event for event in events_at_pause
            if event["status"] == "SUBMITTED"
        ]

        require(
            "Original optimization request recorded",
            bool(submitted_at_pause)
        )

        old_request_id = submitted_at_pause[-1][
            "request_id"
        ]

        print("Invalidated request ID:", old_request_id)

        print("\n=== DRAINING OPTIMIZATION WHILE PAUSED ===\n")

        pause_started = time.monotonic()

        frozen_ok = True
        battery_ok = True
        activation_ok = True
        status_ok = True
        identity_ok = True

        next_print = 0.0

        while True:

            state = worker.get_state()

            elapsed = (
                time.monotonic() - pause_started
            )

            frozen_ok &= (
                physical(state) == frozen
            )

            battery_ok &= (
                state["battery"] == frozen_battery
            )

            activation_ok &= (
                state["route_activations"]
                == activation_count
            )

            status_ok &= (
                state["status"] == "PAUSED"
            )

            identity_ok &= (
                state["mission_version"]
                == paused["mission_version"]
            )

            if elapsed >= next_print:

                print(
                    f"Paused wall={elapsed:.2f}s | "
                    f"simulation={state['time_s']:.3f}s | "
                    f"pending="
                    f"{state['optimization_pending']} | "
                    f"SOC={state['soc_percent']:.9f}%",
                    flush=True
                )

                next_print += 2.0

            if (
                not state["optimization_pending"]
                and elapsed >= 1.0
            ):

                drained = state

                break

            if elapsed > 50.0:

                raise TimeoutError(
                    "Pending optimization did not drain"
                )

            time.sleep(0.02)

        pause_duration = (
            time.monotonic() - pause_started
        )

        snapshots.append(
            dict(
                phase="PAUSED_DRAINED",
                state=drained
            )
        )

        diagnostics = worker.get_diagnostics()

        paused_events = diagnostics["events"]

        old_events = [
            event for event in paused_events
            if event.get("request_id")
            == old_request_id
        ]

        old_comparisons = [
            row for row in diagnostics["energy_history"]
            if row["request_id"] == old_request_id
        ]

        print("\n=== PAUSE VALIDATION ===\n")

        check(
            "Physical state frozen throughout pause",
            frozen_ok
        )

        check(
            "Battery accounting frozen throughout pause",
            battery_ok
        )

        check(
            "No route activation during pause",
            activation_ok
        )

        check(
            "Paused status maintained",
            status_ok
        )

        check(
            "Paused mission identity maintained",
            identity_ok
        )

        check(
            "Pending optimization drained",
            not drained["optimization_pending"]
        )

        check(
            "No pending candidate after drain",
            not drained["candidate_pending"]
        )

        check(
            "No new optimization submitted while paused",
            sum(
                event["status"] == "SUBMITTED"
                for event in paused_events
            ) == len(submitted_at_pause)
        )

        check(
            "Old request never activated",
            not any(
                event["status"] == "ACCEPTED"
                for event in old_events
            )
        )

        check(
            "Old request explicitly rejected",
            any(
                event["status"] == "REJECTED"
                for event in old_events
            )
        )

        check(
            "Old request did not time out or error",
            not any(
                event["status"] in ("TIMEOUT", "ERROR")
                for event in old_events
            )
        )

        print("\nOld request events:")

        for event in old_events:

            print(event)

        print("\nOld request energy comparisons:")

        for row in old_comparisons:

            print(row)

        print("\n=== OPERATOR RESUME ===\n")

        resume_ms = command_latency(
            worker.resume
        )

        resumed = worker.get_state()

        snapshots.append(
            dict(
                phase="RESUMED",
                state=resumed
            )
        )

        require(
            "Resume command acknowledged",
            resumed["status"] == "RUNNING"
        )

        check(
            "Resume increments mission identity",
            resumed["mission_version"]
            > paused["mission_version"]
        )

        check(
            "Resume acknowledgement within 100 ms",
            resume_ms <= 100.0
        )

        running = wait_state(
            worker,
            lambda s: (
                s["status"] == "RUNNING"
                and s["time_s"]
                >= paused["time_s"] + 1.0 - 1e-8
            ),
            timeout=5.0
        )

        check(
            "Simulation advances after resume",
            running["time_s"] > paused["time_s"]
        )

        check(
            "Battery evolution resumes",
            running["battery"] != frozen_battery
        )

        check(
            "Original vessel remains unchanged",
            vessel.time == 0.0
        )

        check(
            "Energy threshold remains unchanged",
            running["energy_threshold_wh"] == 0.05
        )

        check(
            "Forecast revision remains unchanged",
            running["forecast_revision"] == 0
        )

        print("\n=== WAITING FOR NEW OPTIMIZATION ===\n")

        # The next request may be scheduled for
        # the next 30-second simulation interval.

        end = time.monotonic() + 50.0

        new_request = None

        while time.monotonic() < end:

            state = worker.get_state()

            diagnostics = worker.get_diagnostics()

            submissions = [
                event
                for event in diagnostics["events"]
                if (
                    event["status"] == "SUBMITTED"
                    and event.get("request_id")
                    != old_request_id
                )
            ]

            if submissions:

                new_request = submissions[-1]

                break

            if state["status"] != "RUNNING":

                raise RuntimeError(
                    f"Unexpected state: {state['status']}"
                )

            time.sleep(0.05)

        require(
            "New optimization submitted after resume",
            new_request is not None
        )

        print("New request:", new_request)

        check(
            "New request has different identity",
            new_request["request_id"] != old_request_id
        )

        new_id = new_request["request_id"]

        print("\n=== WAITING FOR NEW OPTIMIZATION RESULT ===\n")

        end = time.monotonic() + 50.0

        new_result = None

        while time.monotonic() < end:

            diagnostics = worker.get_diagnostics()

            comparisons = [
                row
                for row in diagnostics["energy_history"]
                if row["request_id"] == new_id
            ]

            if comparisons:

                new_result = comparisons[-1]

                break

            if worker.get_state()["status"] != "RUNNING":

                raise RuntimeError(
                    "Mission stopped unexpectedly"
                )

            time.sleep(0.05)

        require(
            "New genuine energy comparison received",
            new_result is not None
        )

        check(
            "New comparison has valid mission identity",
            new_result["identity_valid"]
        )

        check(
            "New comparison has valid forecast revision",
            new_result["revision_valid"]
        )

        check(
            "New comparison has valid timing",
            new_result["timing_valid"]
        )

        check(
            "New comparison uses production threshold",
            new_result["threshold_wh"] == 0.05
        )

        print("\nNew request energy comparison:")

        print(new_result)

        final = worker.get_state()

        snapshots.append(
            dict(
                phase="RESUMED_VALID_RESULT",
                state=final
            )
        )

        diagnostics = worker.get_diagnostics()

        check(
            "Old request never activated after resume",
            not any(
                event["status"] == "ACCEPTED"
                and event.get("request_id")
                == old_request_id
                for event in diagnostics["events"]
            )
        )

        check(
            "Battery energy accounting remains balanced",
            abs(
                final["battery"][
                    "energy_balance_error_wh"
                ]
            ) < 1e-7
        )

        check(
            "Mission remains operational",
            final["status"] == "RUNNING"
        )

        summary = dict(
            pause_acknowledgement_ms=pause_ms,
            resume_acknowledgement_ms=resume_ms,
            paused_wall_duration_s=pause_duration,
            paused_simulation_time_s=paused["time_s"],
            resumed_simulation_time_s=final["time_s"],
            original_request_id=old_request_id,
            new_request_id=new_id,
            initial_mission_version=pending[
                "mission_version"
            ],
            paused_mission_version=paused[
                "mission_version"
            ],
            resumed_mission_version=resumed[
                "mission_version"
            ],
            old_request_comparisons=len(
                old_comparisons
            ),
            final_soc_percent=final["soc_percent"],
            battery_gain_wh=final["battery_gain_wh"],
            **final["navigation_metrics"]
        )

        print("\n=== PAUSE/RESUME SUMMARY ===\n")

        for key, value in summary.items():

            print(f"{key}: {value}")

    finally:

        print("\n=== ORDERED SHUTDOWN ===\n")

        closed = True

        if worker is not None:

            save_json(
                output / "diagnostics.json",
                worker.get_diagnostics()
            )

            closed = worker.close(timeout=5.0)

            check(
                "Navigation shutdown completed",
                closed
            )

            check(
                "Navigation thread terminated",
                not worker.is_alive
            )

        if closed:

            optimizer.close()

            check(
                "Optimization close returned",
                True
            )

        else:

            check(
                "Safe optimization cleanup possible",
                False
            )

        save_json(
            output / "snapshots.json",
            snapshots
        )

        save_json(
            output / "summary.json",
            summary
        )

        save_csv(
            output / "checks.csv",
            results
        )

        save_json(
            output / "validation.json",
            dict(
                passed=sum(
                    row["passed"]
                    for row in results
                ),
                total=len(results),
                success=all(
                    row["passed"]
                    for row in results
                )
            )
        )

        print("\nResults saved to:")

        print(output.resolve())

        passed = sum(
            row["passed"]
            for row in results
        )

        print("\n" + "=" * 60)

        print(
            f"CHECKS PASSED: {passed} / {len(results)}"
        )

        print("=" * 60)

    if not all(
        row["passed"]
        for row in results
    ):

        raise SystemExit(1)


if __name__ == "__main__":

    multiprocessing.freeze_support()

    run_tests()
