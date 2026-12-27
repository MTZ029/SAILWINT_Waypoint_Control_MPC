"""SAILWINT Chapter 17.8.2D.3.

Genuine full-load stale forecast validation.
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
        / "advanced_full_load_stale"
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
            "Optimization pending immediately before forecast update",
            worker.get_state()["optimization_pending"]
        )

        print("\n=== WIND FORECAST UPDATE ===\n")
        before = worker.get_state()
        submissions = [e for e in worker.get_diagnostics()["events"]
                       if e["status"] == "SUBMITTED"]
        require("Original request recorded", bool(submissions))
        old_id = submissions[-1]["request_id"]
        require("Original forecast revision zero", before["forecast_revision"] == 0)
        updated_wind = forecast("shifting_field", 150.0)
        require("Optimization still pending before update",
                worker.get_state()["optimization_pending"])
        update_ms = command_latency(lambda: worker.update_wind(updated_wind))
        updated = worker.get_state()
        snapshots.append(dict(phase="UPDATED", state=updated))
        print("Forecast update acknowledgement [ms]:", update_ms)
        require("Forecast revision incremented", updated["forecast_revision"] == before["forecast_revision"] + 1)
        check("Update acknowledged within 100 ms", update_ms <= 100.0)
        check("Mission identity unchanged", updated["mission_version"] == before["mission_version"])
        require("Old optimization pending after update", updated["optimization_pending"])
        print("\n=== OBSERVING STALE AND FRESH RESULTS ===\n")
        started = time.monotonic()
        next_print = 0.0
        old_rows = []
        new_rows = []
        new_submissions = []
        identity_ok = revision_ok = status_ok = clock_ok = True
        last_t = updated["time_s"]
        pending_progress = False
        while time.monotonic() - started < 120.0:
            state = worker.get_state()
            diagnostics = worker.get_diagnostics()
            events = diagnostics["events"]
            history = diagnostics["energy_history"]
            status_ok &= state["status"] == "RUNNING"
            identity_ok &= state["mission_version"] == before["mission_version"]
            revision_ok &= state["forecast_revision"] == updated["forecast_revision"]
            clock_ok &= state["time_s"] >= last_t - 1e-8
            pending_progress |= state["optimization_pending"] and state["time_s"] > updated["time_s"] + 0.3
            last_t = state["time_s"]
            old_rows = [r for r in history if r["request_id"] == old_id]
            new_submissions = [e for e in events if e["status"] == "SUBMITTED"
                               and e["request_id"] != old_id
                               and e["forecast_revision"] == updated["forecast_revision"]]
            new_ids = {e["request_id"] for e in new_submissions}
            new_rows = [r for r in history if r["request_id"] in new_ids]
            elapsed = time.monotonic() - started
            if elapsed >= next_print:
                print(f"wall={elapsed:.2f}s | simulation={last_t:.3f}s | "
                      f"revision={state['forecast_revision']} | pending={state['optimization_pending']} | "
                      f"old_results={len(old_rows)} | new_results={len(new_rows)}", flush=True)
                next_print += 2.0
            if not status_ok:
                break
            if old_rows and new_rows:
                break
            time.sleep(0.02)
        final = worker.get_state()
        snapshots.append(dict(phase="FINAL", state=final))
        diagnostics = worker.get_diagnostics()
        old_events = [e for e in diagnostics["events"] if e.get("request_id") == old_id]
        print("\nOld request events:", *old_events, sep="\n")
        print("\nOld comparisons:", *old_rows, sep="\n")
        print("\nNew submissions:", *new_submissions, sep="\n")
        print("\nNew comparisons:", *new_rows, sep="\n")
        print("\n=== STALE FORECAST VALIDATION ===\n")
        check("Mission remains running", status_ok and final["status"] == "RUNNING")
        check("Mission identity preserved", identity_ok and final["mission_version"] == before["mission_version"])
        check("Updated forecast revision preserved", revision_ok)
        check("Simulation time monotonic", clock_ok)
        check("Physics advances during optimization after update", pending_progress)
        check("Battery evolution continues", final["battery"] != before["battery"])
        check("Old genuine comparison received", bool(old_rows))
        check("Old comparison mission identity valid", bool(old_rows) and all(r["identity_valid"] for r in old_rows))
        check("Old comparison forecast revision invalid", bool(old_rows) and all(not r["revision_valid"] for r in old_rows))
        check("Old comparison uses original revision", bool(old_rows) and all(r["forecast_revision"] == before["forecast_revision"] for r in old_rows))
        check("Old request explicitly rejected", any(e["status"] == "REJECTED" for e in old_events))
        check("Old request never activated", not any(e["status"] == "ACCEPTED" for e in old_events) and all(not r["activated"] for r in old_rows))
        check("Old request did not time out or error", not any(e["status"] in ("TIMEOUT", "ERROR") for e in old_events))
        check("New request submitted with updated revision", bool(new_submissions))
        check("New genuine comparison received", bool(new_rows))
        check("New comparison identity valid", bool(new_rows) and all(r["identity_valid"] for r in new_rows))
        check("New comparison revision valid", bool(new_rows) and all(r["revision_valid"] and r["forecast_revision"] == updated["forecast_revision"] for r in new_rows))
        check("New comparison timing valid", bool(new_rows) and all(r["timing_valid"] for r in new_rows))
        check("Production energy threshold preserved", final["energy_threshold_wh"] == 0.05 and all(r["threshold_wh"] == 0.05 for r in old_rows + new_rows))
        check("Battery accounting balanced", abs(final["battery"]["energy_balance_error_wh"]) < 1e-7)
        check("Original vessel unchanged", vessel.time == 0.0)
        summary = dict(update_acknowledgement_ms=update_ms,
                       old_request_id=old_id,
                       new_request_ids=[e["request_id"] for e in new_submissions],
                       initial_forecast_revision=before["forecast_revision"],
                       updated_forecast_revision=updated["forecast_revision"],
                       mission_version=final["mission_version"],
                       update_simulation_time_s=updated["time_s"],
                       final_simulation_time_s=final["time_s"],
                       observation_wall_s=time.monotonic()-started,
                       old_comparisons=len(old_rows), new_comparisons=len(new_rows),
                       final_soc_percent=final["soc_percent"],
                       **final["navigation_metrics"])
        print("\n=== STALE FORECAST SUMMARY ===\n")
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
