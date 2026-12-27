
"""Advanced threaded full-load shifting benchmark.

SAILWINT Chapter 17.8.2C.3D
Simulation only.

Reuses the historical Method E spatial benchmark
and the validated advanced navigation thread.
"""

import math
import time
import multiprocessing

from unittest.mock import patch

from scheduled_wind_session import (
    ScheduledWindSession
)

from pathlib import Path
from datetime import datetime
from collections import Counter

from advanced_vessel_worker import (
    AdvancedVesselWorker
)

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

from test_advanced_threaded_mission import (
    save_csv,
    save_json,
    telemetry_row
)

from test_advanced_vessel_worker import physical


SCENARIO = "shifting_field"

THRESHOLD = 0.05

INITIAL_ENERGY = 800.0

REFERENCE_GAIN = 6.48427115523441

REFERENCE_TIME = 321.5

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


def run_tests():

    output = (
        Path("data")
        / "advanced_full_load"
        / SCENARIO
        / datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )
    )

    output.mkdir(
        parents=True,
        exist_ok=False
    )

    print("\n=== INITIAL ROUTE OPTIMIZATION ===\n")

    print(
        "Generating historical benchmark initial plan...",
        flush=True
    )

    initial, legs, predicted_wh, solve_s = (
        common_plan(SCENARIO)
    )

    vessel = CoupledVessel(
        initial,
        initial_soc=80
    )

    wind = forecast(SCENARIO, 0.0)

    print(
        "Initial solve duration [s]:",
        solve_s
    )

    print(
        "Initial predicted energy [Wh]:",
        predicted_wh
    )

    print("Initial route:")

    for leg in legs:

        print(
            f"{leg.start} -> {leg.end} | "
            f"speed={leg.speed} m/s | "
            f"mandatory={leg.mandatory}"
        )

    require(
        "Historical mandatory waypoint sequence",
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
    navigation_closed = False

    telemetry = []

    pending_progress = 0

    try:

        worker = AdvancedVesselWorker(
            optimizer,
            interval=30.0,
            latency=15.0,
            threshold_wh=THRESHOLD,
            adaptive_latency=True,
            speeds=(0.5, 1.0, 2.0),
            beam_width=3,
            detour_fraction=0.25,
            samples=2,
            horizon=30.0,
            reserve=10.0
        )

        require(
            "Navigation thread initialized",
            worker.wait_ready(timeout=5.0)
        )

        worker.start_mission(
            vessel,
            legs,
            wind,
            DEADLINE
        ).result(timeout=5.0)

        state = worker.get_state()

        require(
            "Full-load mission started",
            state["status"] == "RUNNING"
        )

        check(
            "Production threshold preserved",
            state["energy_threshold_wh"]
            == THRESHOLD
        )

        check(
            "Initial battery energy correct",
            abs(
                state["energy_wh"]
                - INITIAL_ENERGY
            ) < 1e-7
        )

        print("\n=== LIVE FULL-LOAD NAVIGATION ===\n")

        started = time.monotonic()

        previous = state

        next_print = 0.0
        last_logged = -1.0

        while True:

            state = worker.get_state()

            t = state["time_s"]

            wall = time.monotonic() - started

            if (
                state["optimization_pending"]
                and previous["optimization_pending"]
                and t > previous["time_s"] + 1e-9
            ):

                pending_progress += 1

            if t > last_logged + 1e-9:

                telemetry.append(
                    telemetry_row(state, wall)
                )

                last_logged = t

            if t >= next_print:

                print(
                    f"t={t:7.1f}s | "
                    f"wall={wall:7.1f}s | "
                    f"WP={state['waypoint_index']}/2 | "
                    f"SOC={state['soc_percent']:.6f}% | "
                    f"pending="
                    f"{state['optimization_pending']} | "
                    f"activations="
                    f"{state['route_activations']}",
                    flush=True
                )

                next_print += 10.0

            if state["status"] in (
                "SUCCESS",
                "FAILED",
                "ABORTED",
                "CLOSED"
            ):

                final = state

                break

            if wall > DEADLINE + 120.0:

                worker.abort().result(timeout=5.0)

                raise TimeoutError(
                    "Full-load test wall-clock limit exceeded"
                )

            previous = state

            time.sleep(0.02)

        wall_duration = (
            time.monotonic() - started
        )

        diagnostics = worker.get_diagnostics()

        history = diagnostics["energy_history"]

        events = diagnostics["events"]

        latency = diagnostics["latency_history"]

        counts = Counter(
            event["status"]
            for event in events
        )

        valid = [
            row for row in history
            if (
                row["identity_valid"]
                and row["revision_valid"]
                and row["timing_valid"]
            )
        ]

        activated = [
            row for row in history
            if row["activated"]
        ]

        gain = final["battery_gain_wh"]

        metrics = final["navigation_metrics"]

        reached = tuple(
            tuple(point)
            for point in final["reached_waypoints"]
        )

        position = (
            final["vessel"]["x"],
            final["vessel"]["y"]
        )

        goal_error = math.dist(
            position,
            TARGETS[-1]
        )

        print("\n=== MISSION VALIDATION ===\n")

        check(
            "Complete mission succeeds",
            final["status"] == "SUCCESS"
        )

        check(
            "Mission completes before deadline",
            final["time_s"] <= DEADLINE + 1e-7
        )

        check(
            "Mandatory waypoint order preserved",
            reached == TARGETS
        )

        check(
            "Final position within arrival tolerance",
            goal_error <= 2.0 + 1e-8
        )

        check(
            "Original vessel remains unchanged",
            vessel.time == 0.0
        )

        check(
            "Battery energy accounting balanced",
            abs(
                final["battery"][
                    "energy_balance_error_wh"
                ]
            ) < 1e-7
        )

        check(
            "Battery gain consistent",
            abs(
                final["energy_wh"]
                - INITIAL_ENERGY
                - gain
            ) < 1e-7
        )

        check(
            "Positive net battery gain",
            gain > 0.0
        )

        check(
            "SOC remains within physical bounds",
            0 <= final["soc_percent"] <= 100
            and all(
                0 <= row["soc_percent"] <= 100
                for row in telemetry
            )
        )

        print("\n=== OPTIMIZATION VALIDATION ===\n")

        check(
            "Repeated genuine optimization requests",
            counts["SUBMITTED"] >= 2
        )

        check(
            "Physics advances during optimization",
            pending_progress > 0
        )

        check(
            "Repeated valid energy comparisons",
            len(valid) >= 2
        )

        check(
            "Production energy threshold maintained",
            bool(valid)
            and all(
                row["threshold_wh"] == THRESHOLD
                for row in valid
            )
        )

        check(
            "Rejected routes never activated",
            all(
                not row["activated"]
                for row in history
                if not row["accepted"]
            )
        )

        check(
            "Activated routes have valid identity",
            all(
                row["identity_valid"]
                and row["revision_valid"]
                and row["timing_valid"]
                for row in activated
            )
        )

        check(
            "Activated routes passed energy policy",
            all(
                row["accepted"]
                and (
                    row["reason"]
                    == "FEASIBILITY_IMPROVEMENT"
                    or (
                        row["reason"]
                        == "ENERGY_IMPROVEMENT"
                        and row["improvement_wh"] > 1e-9
                        and row["improvement_wh"] + 1e-9
                        >= THRESHOLD
                    )
                )
                for row in activated
            )
        )

        check(
            "Activation count consistent",
            len(activated)
            == final["route_activations"]
            == counts["ACCEPTED"]
        )

        check(
            "Activated request IDs consistent",
            {
                row["request_id"]
                for row in activated
            } == {
                event["request_id"]
                for event in events
                if event["status"] == "ACCEPTED"
            }
        )

        check(
            "No supervisor errors",
            counts["ERROR"] == 0
        )

        check(
            "No optimization timeouts",
            counts["TIMEOUT"] == 0
        )

        check(
            "Adaptive latency observations recorded",
            any(
                row["included"]
                for row in latency
            )
        )

        check(
            "Adaptive prediction horizons bounded",
            all(
                3.0 - 1e-8
                <= row["used_horizon_s"]
                <= 25.0 + 1e-8
                and
                3.0 - 1e-8
                <= row["next_horizon_s"]
                <= 25.0 + 1e-8
                for row in latency
            )
        )

        print("\n=== WIND SHIFT VALIDATION ===\n")

        wind_events = diagnostics.get(
            "wind_events",
            []
        )

        check(
            "Exactly one scheduled wind shift",
            len(wind_events) == 1
        )

        check(
            "Wind shift aligned with simulation clock",
            len(wind_events) == 1
            and abs(
                wind_events[0]["actual_time_s"]
                - 150.0
            ) <= 1e-8
        )

        check(
            "Forecast revision incremented",
            final["forecast_revision"] == 1
        )

        before_shift = [
            row for row in telemetry
            if row["time_s"] < 150.0 - 1e-8
        ]

        after_shift = [
            row for row in telemetry
            if row["time_s"] > 150.0 + 1e-8
        ]

        check(
            "No premature forecast revision",
            bool(before_shift)
            and all(
                row["forecast_revision"] == 0
                for row in before_shift
            )
        )

        check(
            "Updated forecast used after shift",
            bool(after_shift)
            and all(
                row["forecast_revision"] == 1
                for row in after_shift
            )
        )

        post_shift_valid = [
            row for row in valid
            if row["forecast_revision"] == 1
        ]

        check(
            "Valid optimization under revised forecast",
            bool(post_shift_valid)
        )

        stale_results = [
            row for row in history
            if not row["revision_valid"]
        ]

        check(
            "Stale forecast results never activated",
            all(
                not row["activated"]
                for row in stale_results
            )
        )

        post_shift_activations = [
            row for row in activated
            if row["forecast_revision"] == 1
        ]

        check(
            "Beneficial revised-forecast route activated",
            any(
                row["reason"] == "ENERGY_IMPROVEMENT"
                and row["improvement_wh"] + 1e-9
                >= THRESHOLD
                for row in post_shift_activations
            )
        )

        print("\nWind shift events:", wind_events)

        print(
            "Stale forecast comparisons:",
            len(stale_results)
        )

        print(
            "Post-shift valid comparisons:",
            len(post_shift_valid)
        )

        print(
            "Post-shift route activations:",
            len(post_shift_activations)
        )

        print("\n=== TERMINAL STATE PROTECTION ===\n")

        terminal_physical = physical(final)

        time.sleep(0.5)

        after = worker.get_state()

        check(
            "Terminal physical state frozen",
            physical(after) == terminal_physical
        )

        check(
            "Successful mission remains successful",
            after["status"] == "SUCCESS"
        )

        check(
            "No activation after completion",
            after["route_activations"]
            == final["route_activations"]
        )

        print("\n=== TIMING VALIDATION ===\n")

        check(
            "Navigation timing recorded",
            metrics["running_ticks"] > 0
        )

        check(
            "Timing values finite and nonnegative",
            all(
                math.isfinite(value)
                and value >= 0
                for value in metrics.values()
            )
        )

        check(
            "Response includes computation",
            metrics["maximum_response_seconds"]
            >= metrics["maximum_tick_seconds"]
        )

        check(
            "Deadline misses include overruns",
            metrics["deadline_misses"]
            >= metrics["overruns"]
        )

        check(
            "Simulation time monotonic",
            all(
                b["time_s"] >= a["time_s"]
                for a, b in zip(
                    telemetry,
                    telemetry[1:]
                )
            )
        )

        summary = dict(
            scenario=SCENARIO,
            wind_shift_events=len(wind_events),
            stale_forecast_comparisons=len(stale_results),
            post_shift_valid_comparisons=len(post_shift_valid),
            post_shift_activations=len(post_shift_activations),
            status=final["status"],
            mission_time_s=final["time_s"],
            wall_duration_s=wall_duration,
            final_energy_wh=final["energy_wh"],
            battery_gain_wh=gain,
            final_soc_percent=final["soc_percent"],
            goal_error_m=goal_error,
            mandatory_waypoints_reached=len(reached),
            initial_solve_s=solve_s,
            initial_predicted_wh=predicted_wh,
            submitted=counts["SUBMITTED"],
            ready=counts["READY"],
            rejected=counts["REJECTED"],
            route_activations=len(activated),
            energy_comparisons=len(history),
            valid_comparisons=len(valid),
            pending_progress=pending_progress,
            mission_risks=counts["MISSION_RISK"],
            reference_gain_wh=REFERENCE_GAIN,
            reference_time_s=REFERENCE_TIME,
            energy_difference_wh=(
                gain - REFERENCE_GAIN
            ),
            time_difference_s=(
                final["time_s"] - REFERENCE_TIME
            ),
            **metrics
        )

        print("\n=== FULL-LOAD MISSION SUMMARY ===\n")

        for key, value in summary.items():

            print(f"{key}: {value}")

        print("\n=== ENERGY ACCEPTANCE HISTORY ===\n")

        for row in history:

            print(
                f"Request {row['request_id']} | "
                f"Improvement="
                f"{row['improvement_wh']} Wh | "
                f"Reason={row['reason']} | "
                f"Activated={row['activated']}"
            )

        if not activated:

            print(
                "\nNOTE: No route activation observed. "
                "Activation validation remains outstanding."
            )

        save_csv(
            output / "telemetry.csv",
            telemetry
        )

        save_csv(
            output / "energy_history.csv",
            history
        )

        save_csv(
            output / "events.csv",
            events
        )

        save_csv(
            output / "latency_history.csv",
            latency
        )

        save_json(
            output / "summary.json",
            summary
        )

        save_json(
            output / "final_state.json",
            final
        )

        save_json(
            output / "diagnostics.json",
            diagnostics
        )

    finally:

        print("\n=== ORDERED SHUTDOWN ===\n")

        if worker is not None:

            navigation_closed = worker.close(
                timeout=5.0
            )

            check(
                "Navigation shutdown completed",
                navigation_closed
            )

            check(
                "Navigation thread terminated",
                not worker.is_alive
            )

        else:

            navigation_closed = True

        if navigation_closed:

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

    if passed != len(results):

        raise SystemExit(1)


if __name__ == "__main__":

    multiprocessing.freeze_support()

    with patch(
        "advanced_vessel_worker.AdvancedMPCSession",
        ScheduledWindSession
    ):

        run_tests()
