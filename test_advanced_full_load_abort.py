"""SAILWINT Chapter 17.8.2D.2.

Genuine full-load abort validation.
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

    if not callable(getattr(AdvancedVesselWorker, "abort", None)):
        raise RuntimeError("AdvancedVesselWorker.abort interface unavailable; inspect worker source")

    output = (
        Path("data")
        / "advanced_full_load_abort"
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
            "Optimization pending immediately before abort",
            worker.get_state()["optimization_pending"]
        )

        print("\n=== OPERATOR ABORT ===\n")
        submissions = [e for e in worker.get_diagnostics()["events"]
                       if e["status"] == "SUBMITTED"]
        require("Original request recorded", bool(submissions))
        old_id = submissions[-1]["request_id"]
        abort_ms = command_latency(worker.abort)
        aborted = worker.get_state()
        snapshots.append(dict(phase="ABORTED", state=aborted))
        print("Abort acknowledgement [ms]:", abort_ms)
        require("Abort acknowledged", aborted["status"] == "ABORTED")
        check("Abort acknowledgement within 100 ms", abort_ms <= 100.0)
        check("Abort increments mission identity",
              aborted["mission_version"] > pending["mission_version"])
        frozen = physical(aborted)
        battery = aborted["battery"]
        activations = aborted["route_activations"]
        flags = dict(physical=True, battery=True, status=True, identity=True,
                     activations=True, clock=True)
        started = time.monotonic()
        next_print = 0.0
        drained_at = None
        print("\n=== OBSERVING ABORTED MISSION ===\n")
        while True:
            state = worker.get_state()
            elapsed = time.monotonic() - started
            flags["physical"] &= physical(state) == frozen
            flags["battery"] &= state["battery"] == battery
            flags["status"] &= state["status"] == "ABORTED"
            flags["identity"] &= state["mission_version"] == aborted["mission_version"]
            flags["activations"] &= state["route_activations"] == activations
            flags["clock"] &= state["time_s"] == aborted["time_s"]
            if elapsed >= next_print:
                print(f"Aborted wall={elapsed:.2f}s | simulation={state['time_s']:.3f}s | pending={state['optimization_pending']}", flush=True)
                next_print += 2.0
            if not state["optimization_pending"]:
                if drained_at is None:
                    drained_at = elapsed
                if elapsed - drained_at >= 2.0:
                    break
            else:
                drained_at = None
            if elapsed > 50.0:
                break
            time.sleep(0.02)
        final = worker.get_state()
        snapshots.append(dict(phase="ABORT_OBSERVED", state=final))
        diagnostics = worker.get_diagnostics()
        events = diagnostics["events"]
        old_events = [e for e in events if e.get("request_id") == old_id]
        comparisons = [r for r in diagnostics["energy_history"] if r["request_id"] == old_id]
        print("\n=== ABORT VALIDATION ===\n")
        for name, value in flags.items():
            check(f"Aborted mission preserves {name}", value)
        check("No pending optimization after observation", not final["optimization_pending"])
        check("No pending candidate", not final["candidate_pending"])
        check("No new requests after abort", sum(e["status"] == "SUBMITTED" for e in events) == len(submissions))
        check("Old request never activated", not any(e["status"] == "ACCEPTED" for e in old_events))
        check("No activated old comparison", not any(r.get("activated", False) for r in comparisons))
        check("Battery accounting balanced", abs(final["battery"]["energy_balance_error_wh"]) < 1e-7)
        check("Production energy threshold unchanged", final["energy_threshold_wh"] == 0.05)
        print("\nOld request events:")
        for event in old_events:
            print(event)
        print("\nOld request energy comparisons:")
        for row in comparisons:
            print(row)
        # Do not assume abort must drain rather than cancel the worker.
        # Independent OS process termination is tested in D.4.
        print("\n=== ABORT SUMMARY ===\n")
        summary = dict(abort_acknowledgement_ms=abort_ms,
                       observation_wall_s=elapsed, original_request_id=old_id,
                       initial_mission_version=pending["mission_version"],
                       aborted_mission_version=aborted["mission_version"],
                       aborted_simulation_time_s=aborted["time_s"],
                       final_status=final["status"],
                       pending_immediately_after_abort=aborted["optimization_pending"],
                       old_request_comparisons=len(comparisons),
                       final_soc_percent=final["soc_percent"],
                       **final["navigation_metrics"])
        for key, value in summary.items():
            print(f"{key}: {value}")

    except Exception as exc:
        check(f"Experiment completed without exception: {exc}", False)
        raise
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