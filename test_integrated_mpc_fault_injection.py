
"""Simulation-only integrated MPC fault recovery experiments."""

import argparse
import csv
import json
import math
import os

from collections import Counter
from datetime import datetime
from multiprocessing import freeze_support
from pathlib import Path
from time import perf_counter

from async_optimization_worker import WindSnapshot

from test_future_state_predictor import make_active

from continuous_async_navigation_v2 import (
    execute_navigation
)

from recoverable_process_worker import (
    RecoverableProcessWorker
)

from worker_timeout_policy import (
    WorkerTimeoutParameters
)

from mpc_fault_injector import FaultInjectingTask


def check(name, condition):

    assert condition, name

    print(
        name + ": PASSED",
        flush=True
    )


def save_csv(path, rows):

    if not rows:
        return

    # Different event types may have different fields.

    fields = list(dict.fromkeys(
        key
        for row in rows
        for key in row
    ))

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


def run_experiment(scenario):

    print(
        "\n========== "
        + scenario.upper()
        + " ==========",
        flush=True
    )

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = (
        Path("data")
        / "integrated_mpc_fault_injection"
        / scenario
        / stamp
    )

    output.mkdir(
        parents=True,
        exist_ok=False
    )

    markers = output / "process_markers"

    markers.mkdir()

    faults = (
        ()
        if scenario == "nominal"
        else ((1, "STALL"),)
    )

    task = FaultInjectingTask(
        faults=faults,
        marker_directory=str(
            markers.resolve()
        )
    )

    parameters = WorkerTimeoutParameters(
        hard_timeout_s=5.,
        retry_delay_s=.5,
        maximum_consecutive_recoveries=3
    )

    wind = WindSnapshot()

    active = make_active(wind)

    vessel = active.vessel
    battery = vessel.battery

    targets = tuple(
        leg.end
        for leg in active.legs[active.index:]
        if leg.mandatory
    )

    previous_arrivals = tuple(
        active.arrivals
    )

    initial_time = vessel.time

    deadline = 300.

    with RecoverableProcessWorker(
        task,
        parameters
    ) as worker:

        result = execute_navigation(
            active,
            wind,
            worker,
            deadline=deadline,
            interval=30.,
            latency=5.,
            adaptive_latency=True,
            speeds=(1.,),
            detour_fraction=0.
        )

        shutdown_start = perf_counter()

    shutdown_seconds = (
        perf_counter() - shutdown_start
    )

    steps = result["steps"]
    events = result["events"]
    worker_events = result["worker_events"]
    worker_summary = result["worker_summary"]
    latency_history = result["latency_history"]

    counts = Counter(
        event["status"]
        for event in events
    )

    process_records = [
        json.loads(
            path.read_text(
                encoding="utf-8"
            )
        )
        for path in markers.glob(
            "request_*.json"
        )
    ]

    process_records.sort(
        key=lambda row: row["request_id"]
    )

    accepted_ids = {
        event["request_id"]
        for event in events
        if event["status"] == "ACCEPTED"
    }

    failed_ids = {
        event["request_id"]
        for event in events
        if event["status"] in (
            "WORKER_TIMEOUT",
            "WORKER_ERROR"
        )
    }

    submitted_ids = [
        event["request_id"]
        for event in events
        if event["status"] == "SUBMITTED"
    ]

    overruns = sum(
        step["compute_seconds"] > .1
        for step in steps
    )

    planning_steps = sum(
        step["supervisor_state"] == "PLANNING"
        and step["dt"] > 0
        for step in steps
    )

    recovery_steps = sum(
        step["supervisor_state"] in (
            "RECOVERING",
            "COOLDOWN"
        )
        and step["dt"] > 0
        for step in steps
    )

    summary = dict(
        scenario=scenario,
        status=result["status"],
        reason=result["reason"],
        simulation_seconds=result[
            "simulation_seconds"
        ],
        wall_seconds=result["wall_seconds"],
        shutdown_seconds=shutdown_seconds,
        arrival_count=len(result["arrivals"]),
        net_wh=result["net_wh"],
        battery_balance_error_wh=result[
            "battery"
        ]["energy_balance_error_wh"],
        submitted=counts["SUBMITTED"],
        accepted=counts["ACCEPTED"],
        rejected=counts["REJECTED"],
        worker_timeouts=counts["WORKER_TIMEOUT"],
        worker_errors=counts["WORKER_ERROR"],
        worker_recoveries=counts[
            "WORKER_RECOVERED"
        ],
        worker_generation=worker_summary[
            "generation"
        ],
        total_failures=worker_summary[
            "total_failures"
        ],
        consecutive_failures=worker_summary[
            "consecutive_failures"
        ],
        navigation_steps=len(steps),
        planning_steps=planning_steps,
        recovery_steps=recovery_steps,
        max_compute_s=max(
            s["compute_seconds"]
            for s in steps
        ),
        max_lateness_s=max(
            s["start_lateness_seconds"]
            for s in steps
        ),
        overruns=overruns,
        process_ids=sorted({
            row["pid"]
            for row in process_records
        })
    )

    # Save diagnostics before assertions, including
    # diagnostics from an unsuccessful experiment.

    for name in (
        "steps",
        "events",
        "arrivals",
        "worker_events",
        "latency_history"
    ):

        save_csv(
            output / (name + ".csv"),
            result[name]
        )

    save_csv(
        output / "process_records.csv",
        process_records
    )

    save_csv(
        output / "summary.csv",
        [summary]
    )

    for name in (
        "worker_summary",
        "latency_estimator",
        "battery"
    ):

        (output / (name + ".json")).write_text(
            json.dumps(
                result[name],
                indent=2
            ),
            encoding="utf-8"
        )

    print("\nExperiment summary:")

    for key, value in summary.items():

        print(key, ":", value)

    print("\nSupervisor events:")

    for event in events:

        print(event)

    print("\nWorker events:")

    for event in worker_events:

        print(event)

    print("\nProcess records:")

    for row in process_records:

        print(row)

    print("\nAdaptive latency history:")

    for row in latency_history:

        print(row)

    print("\nOutput directory:", output)

    print("\nValidation:")

    # Common mission requirements.

    check(
        "Mission completed",
        result["status"] == "SUCCESS"
    )

    check(
        "Mandatory waypoints reached in order",
        tuple(active.arrivals)
        == previous_arrivals + targets
    )

    check(
        "Every arrival satisfies two-metre radius",
        len(result["arrivals"]) == len(targets)
        and all(
            row["error_m"] <= 2.
            for row in result["arrivals"]
        )
    )

    check(
        "Mission deadline satisfied",
        result["time_s"] <= deadline + 1e-8
    )

    check(
        "Original vessel identity preserved",
        active.vessel is vessel
    )

    check(
        "Original battery identity preserved",
        active.vessel.battery is battery
    )

    check(
        "Battery energy balance preserved",
        abs(summary[
            "battery_balance_error_wh"
        ]) < 1e-7
    )

    check(
        "Integration step bounds preserved",
        all(
            0 <= row["dt"] <= .1 + 1e-8
            for row in steps
        )
    )

    check(
        "Real-time pacing preserved",
        result["wall_seconds"]
        >= result["simulation_seconds"] - .15
    )

    check(
        "Navigation continued during planning",
        planning_steps > 0
    )

    check(
        "At least one genuine MPC route activated",
        len(accepted_ids) >= 1
    )

    check(
        "Unique submitted request identities",
        len(submitted_ids)
        == len(set(submitted_ids))
    )

    check(
        "Planning executed in child processes",
        bool(process_records)
        and all(
            row["pid"] != os.getpid()
            for row in process_records
        )
    )

    check(
        "Failed routes never activated",
        not (accepted_ids & failed_ids)
    )

    check(
        "Failed computations excluded from learning",
        all(
            not row["included"]
            for row in latency_history
            if row["request_id"] in failed_ids
        )
    )

    # Verify the actual worker-event sequence.

    outstanding = None

    for event in worker_events:

        status = event["status"]

        if status == "SUBMITTED":

            assert outstanding is None, (
                "Overlapping requests"
            )

            outstanding = event["request_id"]

        elif status in (
            "COMPLETED",
            "TIMEOUT",
            "ERROR"
        ):

            assert (
                outstanding
                == event["request_id"]
            ), "Worker identity mismatch"

            outstanding = None

    check(
        "No overlapping worker submissions",
        True
    )

    if scenario == "nominal":

        check(
            "No worker failures in nominal mission",
            worker_summary["total_failures"] == 0
        )

        check(
            "No unnecessary worker replacement",
            worker_summary["generation"] == 0
        )

        check(
            "All child tasks executed normally",
            all(
                row["mode"] == "NORMAL"
                for row in process_records
            )
        )

    else:

        check(
            "Exactly one injected timeout",
            counts["WORKER_TIMEOUT"] == 1
            and worker_summary["total_timeouts"] == 1
        )

        check(
            "Timeout belongs to first request",
            failed_ids == {1}
        )

        check(
            "Actual stall executed in child process",
            any(
                row["request_id"] == 1
                and row["mode"] == "STALL"
                for row in process_records
            )
        )

        check(
            "Recovery initiated and completed",
            any(
                row["status"] == "RECOVERY_STARTED"
                for row in worker_events
            )
            and any(
                row["status"] == "RECOVERY_COMPLETED"
                for row in worker_events
            )
        )

        check(
            "Replacement worker generation recorded",
            worker_summary["generation"] >= 1
        )

        check(
            "Navigation continued during recovery",
            recovery_steps > 0
        )

        check(
            "Fresh MPC route accepted after failure",
            any(
                request_id > 1
                for request_id in accepted_ids
            )
        )

        check(
            "Recovery used a fresh navigation snapshot",
            any(
                row["request_id"] > 1
                and row["source_time"] > initial_time
                for row in process_records
            )
        )

        check(
            "Replacement process has a different PID",
            len(summary["process_ids"]) >= 2
        )

        check(
            "Failure latency explicitly excluded",
            any(
                row["request_id"] == 1
                and row["worker_status"] == "TIMEOUT"
                and not row["included"]
                for row in latency_history
            )
        )

        check(
            "Failure streak reset after recovery",
            worker_summary[
                "consecutive_failures"
            ] == 0
        )

        check(
            "Recovery limit not exhausted",
            not worker_summary[
                "recovery_exhausted"
            ]
        )

    check(
        "No observed 100 ms computation overruns",
        overruns == 0
    )

    print(
        "\nALL "
        + scenario.upper()
        + " INTEGRATED TESTS PASSED",
        flush=True
    )

    return summary


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--scenario",
        choices=("nominal", "stall", "both"),
        default="nominal"
    )

    args = parser.parse_args()

    scenarios = (
        ("nominal", "stall")
        if args.scenario == "both"
        else (args.scenario,)
    )

    summaries = [
        run_experiment(scenario)
        for scenario in scenarios
    ]

    print("\n========== FINAL RESULTS ==========")

    for summary in summaries:

        print(summary)

    print("\nALL SELECTED EXPERIMENTS PASSED")


if __name__ == "__main__":

    freeze_support()

    main()
