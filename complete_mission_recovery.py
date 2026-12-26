
"""Simulation-only complete spatial MPC recovery experiment."""

import argparse
import json
import math
import os

from collections import Counter
from dataclasses import replace
from datetime import datetime
from multiprocessing import freeze_support
from pathlib import Path
from time import perf_counter

from async_spatial_regression import forecast, save
from async_spatial_regression import TARGETS, DEADLINE

from future_state_predictor import ActiveNavigation, Leg

from continuous_async_navigation_v2 import execute_navigation

from coupled_vessel_model_advanced import CoupledVessel
from steady_state_optimizer_advanced import optimize_trim

from net_energy_route_planner_advanced import (
    TransitionAwareRoutePlanner
)

from net_energy_segment_advanced import (
    HybridSegmentEvaluator
)

from recoverable_process_worker import (
    RecoverableProcessWorker
)

from worker_timeout_policy import (
    WorkerTimeoutParameters
)

from mpc_fault_injector import FaultInjectingTask


SCENARIO = "shifting_field"

FAULTS = {
    "D1": (),
    "D2": (
        (1, "STALL"),
        (2, "EXCEPTION")
    ),
    "D3": (
        (1, "STALL"),
        (2, "EXCEPTION"),
        (3, "CRASH")
    )
}

PARAMETERS = WorkerTimeoutParameters(
    hard_timeout_s=40.,
    retry_delay_s=2.,
    maximum_consecutive_recoveries=3
)


def actual_wind(x, y, t):

    return forecast(SCENARIO, t)(x, y, t)


def prepare_initial_plan():

    trim = optimize_trim(
        0,
        1,
        5 + 3 * math.exp(-(30 / 35) ** 2),
        270,
        initial_soc=80
    )

    if trim is None:
        raise RuntimeError("Initial trim unavailable")

    initial = replace(
        trim["state"],
        x=0.,
        y=0.
    )

    vessel = CoupledVessel(
        initial,
        initial_soc=80
    )

    planner = TransitionAwareRoutePlanner(
        HybridSegmentEvaluator(
            forecast(SCENARIO, 0.),
            samples=2,
            horizon=30.
        ),
        speeds=(.5, 1., 2.),
        beam_width=3,
        detour_fraction=.25
    )

    print("Computing common initial route...", flush=True)

    tick = perf_counter()

    plan = planner.solve(
        vessel,
        TARGETS,
        DEADLINE - 10.
    )

    elapsed = perf_counter() - tick

    if not plan:
        raise RuntimeError("Initial planning failed")

    legs = tuple(
        Leg(
            tuple(segment["start"]),
            tuple(segment["end"]),
            segment["speed"],
            segment["mandatory_arrival"]
        )
        for segment in plan["segments"]
    )

    assert tuple(
        leg.end for leg in legs
        if leg.mandatory
    ) == TARGETS

    print("Initial planning seconds:", elapsed)
    print("Initial predicted energy:", plan["energy_wh"])
    print("Initial route:", legs)

    return initial, legs, plan["energy_wh"], elapsed


def run_experiment(method, common, root):

    initial, legs, predicted_wh, initial_s = common

    output = root / method

    output.mkdir(
        parents=True,
        exist_ok=False
    )

    markers = output / "process_markers"
    markers.mkdir()

    vessel = CoupledVessel(
        initial,
        initial_soc=80
    )

    battery = vessel.battery

    active = ActiveNavigation(
        vessel,
        legs
    )

    initial_energy = battery.energy_wh

    task = FaultInjectingTask(
        faults=FAULTS[method],
        marker_directory=str(markers.resolve())
    )

    print(
        "\n========== " + method + " ==========",
        flush=True
    )

    print("Injected faults:", FAULTS[method], flush=True)

    with RecoverableProcessWorker(
        task,
        PARAMETERS
    ) as worker:

        result = execute_navigation(
            active,
            actual_wind,
            worker,
            DEADLINE,
            interval=30.,
            latency=15.,
            adaptive_latency=True,
            forecast_at=lambda t: forecast(SCENARIO, t),
            speeds=(.5, 1., 2.),
            beam_width=3,
            detour_fraction=.25,
            samples=2,
            horizon=30.,
            reserve=10.
        )

        shutdown_start = perf_counter()

    shutdown_seconds = (
        perf_counter() - shutdown_start
    )

    events = result["events"]
    steps = result["steps"]
    history = result["latency_history"]
    worker_events = result["worker_events"]
    worker_summary = result["worker_summary"]
    estimator = result["latency_estimator"]
    battery_summary = result["battery"]

    counts = Counter(
        row["status"] for row in events
    )

    worker_counts = Counter(
        row["status"] for row in worker_events
    )

    records = sorted(
        (
            json.loads(
                path.read_text(encoding="utf-8")
            )
            for path in markers.glob("request_*.json")
        ),
        key=lambda row: row["request_id"]
    )

    submitted = [
        row["request_id"]
        for row in events
        if row["status"] == "SUBMITTED"
    ]

    accepted = {
        row["request_id"]
        for row in events
        if row["status"] == "ACCEPTED"
    }

    failed = {
        row["request_id"]
        for row in events
        if row["status"] in (
            "WORKER_TIMEOUT",
            "WORKER_ERROR"
        )
    }

    included = [
        row for row in history
        if row["included"]
    ]

    recovery_seconds = sum(
        row["dt"] for row in steps
        if row["supervisor_state"] in (
            "RECOVERING",
            "COOLDOWN"
        )
    )

    degraded_seconds = sum(
        row["dt"] for row in steps
        if row["supervisor_state"] == "DEGRADED"
    )

    planning_seconds = sum(
        row["dt"] for row in steps
        if row["supervisor_state"] == "PLANNING"
    )

    max_compute = max(
        (row["compute_seconds"] for row in steps),
        default=0.
    )

    max_lateness = max(
        (
            row["start_lateness_seconds"]
            for row in steps
        ),
        default=0.
    )

    overruns = sum(
        row["compute_seconds"] > .1
        for row in steps
    )

    late_starts = sum(
        row["start_lateness_seconds"] > .1
        for row in steps
    )

    deadline_misses = sum(
        row["start_lateness_seconds"]
        + row["compute_seconds"] > row["dt"]
        for row in steps
        if row["dt"] > 0
    )

    summary = dict(
        method=method,
        scenario=SCENARIO,
        status=result["status"],
        reason=result["reason"],
        duration_s=result["simulation_seconds"],
        wall_seconds=result["wall_seconds"],
        deadline_margin_s=DEADLINE-result["time_s"],
        initial_predicted_wh=predicted_wh,
        initial_solve_s=initial_s,
        net_wh=result["net_wh"],
        battery_gain_wh=-result["net_wh"],
        final_soc=battery_summary["soc_percent"],
        battery_balance_error_wh=(
            battery_summary["energy_balance_error_wh"]
        ),
        arrivals=len(result["arrivals"]),
        maximum_arrival_error_m=max(
            (
                row["error_m"]
                for row in result["arrivals"]
            ),
            default=None
        ),
        submitted=len(submitted),
        accepted=len(accepted),
        rejected=counts["REJECTED"],
        worker_timeouts=counts["WORKER_TIMEOUT"],
        worker_errors=counts["WORKER_ERROR"],
        worker_failures=worker_summary["total_failures"],
        worker_generation=worker_summary["generation"],
        consecutive_failures=(
            worker_summary["consecutive_failures"]
        ),
        completed_pool_replacements=(
            worker_counts["RECOVERY_COMPLETED"]
        ),
        recoveries=counts["WORKER_RECOVERED"],
        final_worker_state=worker_summary["state"],
        recovery_exhausted=(
            worker_summary["recovery_exhausted"]
        ),
        forecast_changes=counts["FORECAST_CHANGED"],
        planning_seconds=planning_seconds,
        recovery_seconds=recovery_seconds,
        degraded_seconds=degraded_seconds,
        latency_observations=len(included),
        excluded_observations=len(history)-len(included),
        final_horizon_s=(
            estimator["prediction_horizon_seconds"]
        ),
        maximum_compute_s=max_compute,
        maximum_lateness_s=max_lateness,
        computation_overruns=overruns,
        late_starts_over_100ms=late_starts,
        step_budget_misses=deadline_misses,
        shutdown_seconds=shutdown_seconds
    )

    # Preserve diagnostics even if validation fails.

    for name in (
        "steps",
        "events",
        "arrivals",
        "worker_events",
        "latency_history"
    ):

        save(
            output / (name + ".csv"),
            result[name]
        )

    save(
        output / "process_records.csv",
        records
    )

    save(
        output / "summary.csv",
        [summary]
    )

    for name in (
        "battery",
        "worker_summary",
        "latency_estimator"
    ):

        (output / (name + ".json")).write_text(
            json.dumps(result[name], indent=2),
            encoding="utf-8"
        )

    # Check worker submission ordering.

    outstanding = None
    valid_sequence = True

    for row in worker_events:

        status = row["status"]

        if status == "SUBMITTED":

            if outstanding is not None:
                valid_sequence = False

            outstanding = row["request_id"]

        elif status in (
            "COMPLETED",
            "TIMEOUT",
            "ERROR"
        ):

            if outstanding != row["request_id"]:
                valid_sequence = False

            outstanding = None

    expected_faults = list(FAULTS[method])

    observed_faults = [
        (row["request_id"], row["mode"])
        for row in records
        if row["mode"] != "NORMAL"
    ]

    expected_failure_ids = {
        rid for rid, mode in expected_faults
    }

    expected_timeouts = sum(
        mode == "STALL"
        for rid, mode in expected_faults
    )

    failure_history = [
        row for row in history
        if row["request_id"] in failed
    ]

    expected_reasons = {
        "STALL": "Hard worker timeout exceeded",
        "EXCEPTION": "Intentional MPC pipeline exception",
        "CRASH": "BrokenProcessPool"
    }

    failure_events = [
        row for row in worker_events
        if row["status"] in ("TIMEOUT", "ERROR")
    ]

    checks = dict(
        mission_completed=(
            result["status"] == "SUCCESS"
        ),
        mandatory_arrivals=(
            tuple(active.arrivals) == TARGETS
            and len(result["arrivals"]) == len(TARGETS)
            and all(
                row["error_m"] <= 2.
                for row in result["arrivals"]
            )
        ),
        deadline_satisfied=(
            result["time_s"] <= DEADLINE + 1e-8
        ),
        vessel_identity_preserved=(
            active.vessel is vessel
        ),
        battery_identity_preserved=(
            active.vessel.battery is battery
        ),
        battery_balance=(
            abs(
                battery_summary["energy_balance_error_wh"]
            ) < 1e-7
            and 0 <= battery_summary["soc_percent"] <= 100
            and math.isclose(
                result["net_wh"],
                initial_energy
                - battery_summary["remaining_energy_wh"],
                rel_tol=0.,
                abs_tol=1e-7
            )
        ),
        integration_bounds=all(
            0 <= row["dt"] <= .1 + 1e-8
            for row in steps
        ),
        pacing=(
            result["wall_seconds"]
            >= result["simulation_seconds"] - .15
        ),
        navigation_during_planning=(
            planning_seconds > 0
        ),
        forecast_change_observed=(
            counts["FORECAST_CHANGED"] == 1
        ),
        current_forecast_activations=all(
            row["forecast_revision"]
            == row["current_forecast_revision"]
            for row in events
            if row["status"] == "ACCEPTED"
        ),
        unique_request_ids=(
            len(submitted) == len(set(submitted))
        ),
        worker_sequence=valid_sequence,
        child_process_execution=(
            bool(records)
            and all(
                row["pid"] != os.getpid()
                for row in records
            )
        ),
        exact_fault_sequence=(
            observed_faults == expected_faults
        ),
        correct_failure_identities=(
            failed == expected_failure_ids
        ),
        correct_failure_counts=(
            worker_summary["total_failures"]
            == len(expected_faults)
            and worker_summary["total_timeouts"]
            == expected_timeouts
            and counts["WORKER_TIMEOUT"]
            == expected_timeouts
            and counts["WORKER_ERROR"]
            == len(expected_faults)-expected_timeouts
        ),
        correct_failure_reasons=(
            len(failure_events) == len(expected_faults)
            and all(
                row["request_id"] == rid
                and row["status"] == (
                    "TIMEOUT" if mode == "STALL"
                    else "ERROR"
                )
                and expected_reasons[mode] in row["reason"]
                for row, (rid, mode) in zip(
                    failure_events,
                    expected_faults
                )
            )
        ),
        failed_routes_never_activated=(
            not (accepted & failed)
        ),
        failed_latency_excluded=(
            {row["request_id"] for row in failure_history}
            == failed
            and len(failure_history) == len(failed)
            and all(
                not row["included"]
                for row in failure_history
            )
        ),
        adaptive_observation_count=(
            estimator["observations"] == len(included)
        ),
        adaptive_horizon_bounds=all(
            3.-1e-8 <= row["used_horizon_s"] <= 25.+1e-8
            and
            3.-1e-8 <= row["next_horizon_s"] <= 25.+1e-8
            for row in history
        ),
        no_worker_management_failure=(
            worker_summary["fatal_error"] is None
            and worker_counts["RECOVERY_FAILED"] == 0
        ),
        no_unexpected_supervisor_error=(
            counts["ERROR"] == 0
        )
    )

    if method == "D1":

        checks.update(
            genuine_mpc_activation=bool(accepted),
            adaptive_learning=len(included) > 0,
            no_recovery=(
                worker_summary["generation"] == 0
                and worker_counts["RECOVERY_STARTED"] == 0
            ),
            no_degraded_operation=(
                degraded_seconds == 0
                and not worker_summary["recovery_exhausted"]
            )
        )

    elif method == "D2":

        recovered_records = [
            row for row in records
            if row["request_id"] in accepted
            and row["request_id"] > 2
        ]

        failed_records = [
            row for row in records
            if row["request_id"] in failed
        ]

        checks.update(
            two_pool_replacements=(
                worker_summary["generation"] == 2
                and worker_counts["RECOVERY_COMPLETED"] == 2
            ),
            two_recoveries=(
                counts["WORKER_RECOVERED"] == 2
            ),
            navigation_during_recovery=(
                recovery_seconds > 0
            ),
            fresh_route_after_failure=(
                bool(recovered_records)
                and bool(failed_records)
                and all(
                    row["mode"] == "NORMAL"
                    and row["source_time"] >
                    max(
                        failed_row["source_time"]
                        for failed_row in failed_records
                    )
                    and row["pid"] not in {
                        failed_row["pid"]
                        for failed_row in failed_records
                    }
                    for row in recovered_records
                )
            ),
            failure_streak_reset=(
                worker_summary["consecutive_failures"] == 0
            ),
            adaptive_learning_resumed=(
                len(included) > 0
            ),
            no_degraded_operation=(
                degraded_seconds == 0
                and not worker_summary["recovery_exhausted"]
            )
        )

    elif method == "D3":

        degraded_events = [
            row for row in events
            if row["status"] == "DEGRADED"
        ]

        degraded_at = (
            degraded_events[0]["time_s"]
            if degraded_events else math.inf
        )

        checks.update(
            exactly_three_requests=(
                submitted == [1, 2, 3]
            ),
            three_pool_replacements=(
                worker_summary["generation"] == 3
                and worker_counts["RECOVERY_COMPLETED"] == 3
            ),
            two_recoveries=(
                counts["WORKER_RECOVERED"] == 2
            ),
            exhausted=(
                worker_summary["state"] == "EXHAUSTED"
                and worker_summary["recovery_exhausted"]
                and worker_summary["consecutive_failures"] == 3
            ),
            no_successful_optimization=(
                worker_summary["total_completions"] == 0
                and not accepted
            ),
            original_route_preserved=(
                tuple(active.legs) == legs
            ),
            navigation_during_recovery=(
                recovery_seconds > 0
            ),
            degraded_navigation=(
                degraded_seconds > 0
                and len(degraded_events) == 1
                and result["time_s"] > degraded_at
            ),
            degraded_mode_persistent=all(
                row["supervisor_state"] == "DEGRADED"
                for row in steps
                if row["time_s"] >= degraded_at
            ),
            no_requests_after_exhaustion=not any(
                row["status"] == "SUBMITTED"
                and row["time_s"] >= degraded_at
                for row in events
            ),
            no_adaptive_learning=(
                not included
                and math.isclose(
                    estimator["prediction_horizon_seconds"],
                    15.,
                    rel_tol=0.,
                    abs_tol=1e-10
                )
            ),
            no_outstanding_request=(
                outstanding is None
                and not worker_summary["busy"]
            )
        )

    passed = all(checks.values())

    summary["functional_validation_passed"] = passed

    save(
        output / "summary.csv",
        [summary]
    )

    save(
        output / "validation.csv",
        [
            dict(check=name, passed=value)
            for name, value in checks.items()
        ]
    )

    print("\nExperiment summary:")

    for name, value in summary.items():
        print(name, ":", value)

    print("\nValidation:")

    for name, value in checks.items():

        print(
            name + ":",
            "PASSED" if value else "FAILED"
        )

    print("\nTiming diagnostics:")

    print("Computation overruns:", overruns)
    print("Late starts over 100 ms:", late_starts)
    print("Individual step budget misses:", deadline_misses)

    print("\nOutput:", output)

    print(
        "\nALL FUNCTIONAL CHECKS PASSED"
        if passed
        else "\nFUNCTIONAL VALIDATION REQUIRES REVIEW"
    )

    return summary, passed


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--method",
        choices=("D1", "D2", "D3", "all"),
        default="D1"
    )

    args = parser.parse_args()

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    root = (
        Path("data")
        / "complete_mission_recovery"
        / stamp
    )

    root.mkdir(
        parents=True,
        exist_ok=False
    )

    common = prepare_initial_plan()

    methods = (
        ("D1", "D2", "D3")
        if args.method == "all"
        else (args.method,)
    )

    summaries = []
    passed = True

    for method in methods:

        summary, ok = run_experiment(
            method,
            common,
            root
        )

        summaries.append(summary)
        passed = passed and ok

        save(
            root / "comparison.csv",
            summaries
        )

    print("\n========== FINAL RESULTS ==========")

    for row in summaries:
        print(row)

    print("\nOutput directory:", root)

    print(
        "\nALL SELECTED EXPERIMENTS PASSED"
        if passed
        else "\nEXPERIMENTS REQUIRE REVIEW"
    )

    raise SystemExit(0 if passed else 1)


if __name__ == "__main__":

    freeze_support()
    main()
