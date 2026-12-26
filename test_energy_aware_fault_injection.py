"""Energy-aware asynchronous MPC fault tests. Simulation only."""

import argparse
import json
import os

from collections import Counter
from datetime import datetime
from multiprocessing import freeze_support
from pathlib import Path

from async_optimization_worker import WindSnapshot
from continuous_async_navigation_v2 import execute_navigation
from recoverable_process_worker import RecoverableProcessWorker
from worker_timeout_policy import WorkerTimeoutParameters
from mpc_fault_injector import FaultInjectingTask
from energy_aware_acceptance import EnergyAcceptancePolicy
from test_future_state_predictor import make_active
from test_integrated_mpc_fault_injection import save_csv


FAULTS = {
    "nominal": (),
    "stall": ((1, "STALL"),),
    "exception": ((1, "EXCEPTION"),),
    "crash": ((1, "CRASH"),),
    "exhaustion": (
        (1, "STALL"),
        (2, "EXCEPTION"),
        (3, "CRASH"),
    ),
}


def run(scenario):

    print("\n==========", scenario.upper(), "==========")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")

    output = (
        Path("data")
        / "energy_aware_fault_injection"
        / scenario
        / stamp
    )

    output.mkdir(parents=True, exist_ok=False)

    markers = output / "process_markers"
    markers.mkdir()

    wind = WindSnapshot()
    active = make_active(wind)

    original_legs = tuple(active.legs)

    expected_arrivals = tuple(active.arrivals) + tuple(
        leg.end
        for leg in active.legs[active.index:]
        if leg.mandatory
    )

    task = FaultInjectingTask(
        faults=FAULTS[scenario],
        marker_directory=str(markers.resolve()),
    )

    parameters = WorkerTimeoutParameters(
        hard_timeout_s=5.,
        retry_delay_s=.5,
        maximum_consecutive_recoveries=3,
    )

    with RecoverableProcessWorker(
        task,
        parameters,
    ) as worker:

        result = execute_navigation(
            active,
            wind,
            worker,
            deadline=300.,
            interval=30.,
            latency=5.,
            adaptive_latency=True,
            speeds=(1.,),
            detour_fraction=0.,
            energy_policy=EnergyAcceptancePolicy(.05),
        )

    events = result["events"]
    steps = result["steps"]
    history = result["energy_history"]
    worker_summary = result["worker_summary"]

    counts = Counter(
        row["status"] for row in events
    )

    failed_ids = {
        row["request_id"]
        for row in events
        if row["status"] in (
            "WORKER_TIMEOUT",
            "WORKER_ERROR",
        )
    }

    accepted_ids = {
        row["request_id"]
        for row in events
        if row["status"] == "ACCEPTED"
    }

    activated_ids = {
        row["request_id"]
        for row in history
        if row["activated"]
    }

    process_records = [
        json.loads(path.read_text(encoding="utf-8"))
        for path in markers.glob("request_*.json")
    ]

    overruns = sum(
        row["compute_seconds"] > .1
        for row in steps
    )

    budget_misses = sum(
        row["start_lateness_seconds"]
        + row["compute_seconds"] > row["dt"] + 1e-9
        for row in steps
        if row["dt"] > 0
    )

    degraded_seconds = sum(
        row["dt"]
        for row in steps
        if row["supervisor_state"] == "DEGRADED"
    )

    summary = dict(
        scenario=scenario,
        status=result["status"],
        simulation_seconds=result["simulation_seconds"],
        wall_seconds=result["wall_seconds"],
        net_wh=result["net_wh"],
        arrivals=len(result["arrivals"]),
        submitted=counts["SUBMITTED"],
        activated=len(activated_ids),
        energy_comparisons=len(history),
        energy_rejections=sum(
            not row["accepted"] for row in history
        ),
        worker_timeouts=counts["WORKER_TIMEOUT"],
        worker_errors=counts["WORKER_ERROR"],
        degraded_seconds=degraded_seconds,
        computation_overruns=overruns,
        step_budget_misses=budget_misses,
        max_compute_seconds=max(
            row["compute_seconds"] for row in steps
        ),
        max_lateness_seconds=max(
            row["start_lateness_seconds"]
            for row in steps
        ),
    )

    save_csv(output / "summary.csv", [summary])
    save_csv(output / "energy_history.csv", history)
    save_csv(output / "events.csv", events)
    save_csv(output / "steps.csv", steps)
    save_csv(output / "arrivals.csv", result["arrivals"])
    save_csv(output / "worker_events.csv", result["worker_events"])
    save_csv(output / "latency_history.csv", result["latency_history"])
    save_csv(output / "worker_summary.csv", [worker_summary])
    save_csv(output / "process_records.csv", process_records)

    passed = 0

    def check(name, condition):
        nonlocal passed
        assert condition, name
        passed += 1
        print(name + ": PASSED", flush=True)

    check(
        "Mission completed",
        result["status"] == "SUCCESS",
    )

    check(
        "Ordered mandatory waypoints reached",
        tuple(active.arrivals) == expected_arrivals,
    )

    check(
        "Deadline respected",
        active.vessel.time <= 300. + 1e-8,
    )

    check(
        "Independent worker processes",
        bool(process_records)
        and all(
            row["pid"] != os.getpid()
            for row in process_records
        ),
    )

    check(
        "Requested faults executed",
        all(
            any(
                row["request_id"] == request_id
                and row["mode"] == mode
                for row in process_records
            )
            for request_id, mode in FAULTS[scenario]
        ),
    )

    check(
        "Failed requests never activated",
        not (failed_ids & accepted_ids),
    )

    check(
        "Activation diagnostics consistent",
        activated_ids == accepted_ids,
    )

    check(
        "Rejected comparisons never activated",
        all(
            not row["activated"]
            for row in history
            if not row["accepted"]
        ),
    )

    check(
        "Battery energy accounting",
        abs(
            result["battery"]["energy_balance_error_wh"]
        ) < 1e-8,
    )

    if scenario == "exhaustion":

        check(
            "Recovery exhausted",
            worker_summary["recovery_exhausted"],
        )

        check(
            "Three failed requests",
            len(failed_ids) == 3,
        )

        check(
            "Original route preserved",
            tuple(active.legs) == original_legs,
        )

        check(
            "Degraded navigation continued",
            degraded_seconds > 0,
        )

        check(
            "No candidate activated",
            not activated_ids,
        )

    else:

        check(
            "Energy comparisons completed",
            len(history) > 0,
        )

        check(
            "Recovery limit not exhausted",
            not worker_summary["recovery_exhausted"],
        )

        if scenario == "nominal":

            check(
                "No worker failures",
                not failed_ids,
            )

        else:

            check(
                "Expected worker failure detected",
                1 in failed_ids,
            )

            expected_event = (
                "WORKER_TIMEOUT"
                if scenario == "stall"
                else "WORKER_ERROR"
            )

            check(
                "Correct failure classification",
                counts[expected_event] == 1,
            )

            check(
                "Successful comparison after failure",
                any(
                    row["request_id"] > 1
                    for row in history
                ),
            )

    print("\nSUMMARY:", summary)
    print("OUTPUT:", output)
    print("CHECKS PASSED:", passed)
    print("ALL", scenario.upper(), "ENERGY FAULT TESTS PASSED")

    return summary


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--scenario",
        choices=tuple(FAULTS) + ("all",),
        default="nominal",
    )

    args = parser.parse_args()

    scenarios = (
        tuple(FAULTS)
        if args.scenario == "all"
        else (args.scenario,)
    )

    for scenario in scenarios:
        run(scenario)

    print("\nALL SELECTED ENERGY FAULT EXPERIMENTS PASSED")


if __name__ == "__main__":
    freeze_support()
    main()
