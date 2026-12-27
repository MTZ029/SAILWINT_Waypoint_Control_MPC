
"""Complete advanced threaded mission validation.

SAILWINT Chapter 17.8.2C.3C
Simulation only.

Genuine recoverable multiprocessing optimization,
background navigation, adaptive latency and Method E.
"""

import csv
import json
import math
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

from test_advanced_vessel_worker import (
    fixture,
    physical
)


REFERENCE_TIME = 58.9
REFERENCE_GAIN = 1.3026273076706048

DEADLINE = 300.0
INITIAL_ENERGY = 800.0
THRESHOLD = 0.05

TARGETS = (
    (0.0, 15.0),
    (10.0, 60.0)
)

results = []


def check(name, condition):

    passed = bool(condition)

    results.append(passed)

    print(
        f"{'PASS' if passed else 'FAIL'} | {name}",
        flush=True
    )


def require(name, condition):

    check(name, condition)

    if not condition:

        raise AssertionError(name)


def save_csv(path, rows):

    if not rows:

        return

    fields = list(
        dict.fromkeys(
            key
            for row in rows
            for key in row
        )
    )

    with path.open(
        "w",
        newline="",
        encoding="utf-8"
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=fields
        )

        writer.writeheader()
        writer.writerows(rows)


def save_json(path, data):

    with path.open(
        "w",
        encoding="utf-8"
    ) as file:

        json.dump(
            data,
            file,
            indent=2,
            default=str
        )


def telemetry_row(state, wall_elapsed):

    vessel = state["vessel"]
    metrics = state["navigation_metrics"]

    return dict(
        wall_time_s=wall_elapsed,
        time_s=state["time_s"],
        status=state["status"],
        x_m=vessel["x"],
        y_m=vessel["y"],
        heading_deg=vessel["heading"],
        speed_mps=state["speed_mps"],
        energy_wh=state["energy_wh"],
        battery_gain_wh=state["battery_gain_wh"],
        soc_percent=state["soc_percent"],
        waypoint_index=state["waypoint_index"],
        waypoint_count=state["waypoint_count"],
        optimization_pending=state[
            "optimization_pending"
        ],
        candidate_pending=state[
            "candidate_pending"
        ],
        route_activations=state[
            "route_activations"
        ],
        forecast_revision=state[
            "forecast_revision"
        ],
        **metrics
    )


def run_tests():

    print(
        "\n=== COMPLETE ADVANCED THREADED MISSION ===\n"
    )

    output = (
        Path("data")
        / "advanced_threaded_mission"
        / datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )
    )

    output.mkdir(
        parents=True,
        exist_ok=False
    )

    vessel, legs, wind = fixture()

    optimizer = RecoverablePlanningPipeline(
        parameters=WorkerTimeoutParameters(
            hard_timeout_s=40.0,
            retry_delay_s=2.0,
            maximum_consecutive_recoveries=3
        )
    )

    worker = None
    final = None
    diagnostics = {}
    telemetry = []

    pending_progress = 0
    pending_observations = 0

    navigation_closed = False

    try:

        worker = AdvancedVesselWorker(
            optimizer,
            interval=30.0,
            latency=15.0,
            threshold_wh=THRESHOLD,
            adaptive_latency=True,
            speeds=(1.0,),
            detour_fraction=0.0,
            beam_width=3,
            samples=2,
            horizon=30.0,
            reserve=10.0
        )

        require(
            "Navigation thread initialized",
            worker.wait_ready(timeout=5.0)
        )

        require(
            "Initial IDLE status",
            worker.get_state()["status"] == "IDLE"
        )

        worker.start_mission(
            vessel,
            legs,
            wind,
            DEADLINE
        ).result(timeout=5.0)

        initial = worker.get_state()

        require(
            "Mission started",
            initial["status"] == "RUNNING"
        )

        check(
            "Production threshold preserved",
            initial["energy_threshold_wh"]
            == THRESHOLD
        )

        check(
            "Original mandatory waypoint count",
            initial["waypoint_count"] == 2
        )

        check(
            "Initial battery energy correct",
            abs(
                initial["energy_wh"]
                - INITIAL_ENERGY
            ) < 1e-7
        )

        print("\n=== LIVE MISSION EXECUTION ===\n")

        started = time.monotonic()

        previous = initial

        last_logged_time = -1.0
        next_print = 0.0

        while True:

            state = worker.get_state()

            wall_elapsed = (
                time.monotonic() - started
            )

            current_time = state["time_s"]

            if state["optimization_pending"]:

                pending_observations += 1

                if (
                    previous["optimization_pending"]
                    and current_time
                    > previous["time_s"] + 1e-9
                ):

                    pending_progress += 1

            if (
                current_time
                > last_logged_time + 1e-9
            ):

                telemetry.append(
                    telemetry_row(
                        state,
                        wall_elapsed
                    )
                )

                last_logged_time = current_time

            if current_time >= next_print:

                print(
                    f"t={current_time:6.1f}s | "
                    f"wall={wall_elapsed:6.1f}s | "
                    f"WP={state['waypoint_index']}/2 | "
                    f"SOC={state['soc_percent']:.6f}% | "
                    f"pending="
                    f"{state['optimization_pending']} | "
                    f"activations="
                    f"{state['route_activations']}",
                    flush=True
                )

                next_print += 5.0

            if state["status"] in (
                "SUCCESS",
                "FAILED",
                "ABORTED",
                "CLOSED"
            ):

                final = state

                break

            if wall_elapsed > 120.0:

                worker.abort().result(timeout=5.0)

                raise TimeoutError(
                    "Mission exceeded test wall-clock limit"
                )

            previous = state

            time.sleep(0.02)

        wall_duration = (
            time.monotonic() - started
        )

        diagnostics = worker.get_diagnostics()

        energy_history = diagnostics.get(
            "energy_history",
            []
        )

        events = diagnostics.get(
            "events",
            []
        )

        latency_history = diagnostics.get(
            "latency_history",
            []
        )

        metrics = final["navigation_metrics"]

        print("\n=== MISSION VALIDATION ===\n")

        check(
            "Complete mission succeeds",
            final["status"] == "SUCCESS"
        )

        check(
            "Mission completes before deadline",
            final["time_s"] <= DEADLINE
        )

        check(
            "Both mandatory waypoints reached",
            final["waypoint_index"] == 2
        )

        reached = tuple(
            tuple(point)
            for point in final["reached_waypoints"]
        )

        check(
            "Mandatory waypoint order preserved",
            reached == TARGETS
        )

        position = (
            final["vessel"]["x"],
            final["vessel"]["y"]
        )

        goal_error = math.dist(
            position,
            TARGETS[-1]
        )

        check(
            "Final position within 2 m tolerance",
            goal_error <= 2.0 + 1e-8
        )

        check(
            "Original input vessel unchanged",
            vessel.time == 0.0
        )

        check(
            "Simulation time never decreases",
            all(
                b["time_s"] >= a["time_s"]
                for a, b in zip(
                    telemetry,
                    telemetry[1:]
                )
            )
        )

        print("\n=== ENERGY VALIDATION ===\n")

        gain = final["battery_gain_wh"]

        check(
            "Battery gains net energy",
            gain > 0.0
        )

        check(
            "Battery energy gain consistent",
            abs(
                final["energy_wh"]
                - INITIAL_ENERGY
                - gain
            ) < 1e-7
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
            "Final SOC within physical bounds",
            0.0 <= final["soc_percent"] <= 100.0
        )

        check(
            "Recorded SOC values within bounds",
            all(
                0.0 <= row["soc_percent"] <= 100.0
                for row in telemetry
            )
        )

        print("\n=== MULTIPROCESSING VALIDATION ===\n")

        check(
            "Optimization observed pending",
            pending_observations > 0
        )

        check(
            "Physics advances while optimization pending",
            pending_progress > 0
        )

        check(
            "Repeated genuine energy comparisons",
            len(energy_history) >= 2
        )

        valid_comparisons = [
            row
            for row in energy_history
            if (
                row.get("identity_valid")
                and row.get("revision_valid")
                and row.get("timing_valid")
            )
        ]

        check(
            "At least two valid energy comparisons",
            len(valid_comparisons) >= 2
        )

        check(
            "Production threshold used throughout",
            bool(valid_comparisons)
            and all(
                row.get("threshold_wh")
                == THRESHOLD
                for row in valid_comparisons
            )
        )

        activated = [
            row
            for row in energy_history
            if row.get("activated")
        ]

        check(
            "All activated routes passed energy policy",
            all(
                row.get("accepted")
                and row.get("identity_valid")
                and row.get("revision_valid")
                and row.get("timing_valid")
                for row in activated
            )
        )

        check(
            "Route activation count consistent",
            len(activated)
            == final["route_activations"]
        )

        check(
            "No valid comparison reports mission risk",
            not any(
                row.get("mission_risk")
                for row in valid_comparisons
            )
        )

        check(
            "Adaptive latency history recorded",
            bool(latency_history)
        )

        print("\n=== TERMINAL STATE PROTECTION ===\n")

        terminal_physical = physical(final)

        time.sleep(0.5)

        after = worker.get_state()

        check(
            "Successful mission remains successful",
            after["status"] == "SUCCESS"
        )

        check(
            "Terminal physical state frozen",
            physical(after) == terminal_physical
        )

        check(
            "No activation after mission completion",
            after["route_activations"]
            == final["route_activations"]
        )

        print("\n=== TIMING VALIDATION ===\n")

        check(
            "Navigation timing measurements recorded",
            metrics["running_ticks"] > 0
        )

        check(
            "Maximum response measurement consistent",
            metrics["maximum_response_seconds"]
            >= metrics["maximum_tick_seconds"]
        )

        check(
            "Deadline miss count includes overruns",
            metrics["deadline_misses"]
            >= metrics["overruns"]
        )

        check(
            "Timing measurements finite",
            all(
                math.isfinite(value)
                and value >= 0
                for value in metrics.values()
            )
        )

        time_error = (
            final["time_s"] - REFERENCE_TIME
        )

        energy_difference = (
            gain - REFERENCE_GAIN
        )

        summary = dict(
            status=final["status"],
            mission_time_s=final["time_s"],
            wall_duration_s=wall_duration,
            final_energy_wh=final["energy_wh"],
            battery_gain_wh=gain,
            final_soc_percent=final["soc_percent"],
            goal_error_m=goal_error,
            mandatory_waypoints_reached=len(reached),
            route_activations=final["route_activations"],
            energy_comparisons=len(energy_history),
            valid_comparisons=len(valid_comparisons),
            pending_observations=pending_observations,
            pending_progress=pending_progress,
            reference_time_s=REFERENCE_TIME,
            reference_gain_wh=REFERENCE_GAIN,
            time_difference_s=time_error,
            energy_difference_wh=energy_difference,
            **metrics
        )

        print("\n=== COMPLETE MISSION SUMMARY ===\n")

        for key, value in summary.items():

            print(f"{key}: {value}")

        print("\n=== ENERGY COMPARISONS ===\n")

        for row in energy_history:

            print(
                f"Request {row.get('request_id')} | "
                f"Improvement="
                f"{row.get('improvement_wh')} Wh | "
                f"Reason={row.get('reason')} | "
                f"Activated={row.get('activated')}"
            )

        save_csv(
            output / "telemetry.csv",
            telemetry
        )

        save_csv(
            output / "energy_history.csv",
            energy_history
        )

        save_csv(
            output / "events.csv",
            events
        )

        save_csv(
            output / "latency_history.csv",
            latency_history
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

        save_json(
            output / "validation.json",
            dict(
                passed=sum(results),
                total=len(results),
                success=all(results)
            )
        )

        print("\nResults saved to:")

        print(output.resolve())

    print("\n" + "=" * 60)

    print(
        f"CHECKS PASSED: "
        f"{sum(results)} / {len(results)}"
    )

    print("=" * 60)

    if not all(results):

        raise SystemExit(1)


if __name__ == "__main__":

    multiprocessing.freeze_support()

    run_tests()
