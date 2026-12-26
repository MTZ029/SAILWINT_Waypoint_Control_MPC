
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

    fault_modes = {
        "nominal": None,
        "stall": "STALL",
        "exception": "EXCEPTION",
        "crash": "CRASH",
        "exhaustion": None
    }

    fault_mode = fault_modes[scenario]

    faults = (
        ()
        if fault_mode is None
        else ((1, fault_mode),)
    )

    if scenario == "exhaustion":

        faults = (
            (1, "STALL"),
            (2, "EXCEPTION"),
            (3, "CRASH")
        )

    expected_worker_status = (
        "TIMEOUT"
        if scenario == "stall"
        else "ERROR"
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

    original_legs = tuple(active.legs)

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

    degraded_steps = sum(
        step["supervisor_state"] == "DEGRADED"
        and step["dt"] > 0
        for step in steps
    )

    degraded_seconds = sum(
        step["dt"]
        for step in steps
        if step["supervisor_state"] == "DEGRADED"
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
        degraded_steps=degraded_steps,
        degraded_seconds=degraded_seconds,
        final_worker_state=worker_summary["state"],
        recovery_exhausted=worker_summary[
            "recovery_exhausted"
        ],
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

    if scenario == "exhaustion":

        check(
            "No MPC route activated during exhaustion",
            not accepted_ids
            and counts["ACCEPTED"] == 0
        )

    else:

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

    elif scenario == "exhaustion":

        check(
            "Exactly three requests submitted",
            submitted_ids == [1, 2, 3]
        )

        check(
            "Exactly three worker failures",
            worker_summary["total_failures"] == 3
            and failed_ids == {1, 2, 3}
        )

        check(
            "One timeout and two worker errors",
            counts["WORKER_TIMEOUT"] == 1
            and counts["WORKER_ERROR"] == 2
            and worker_summary["total_timeouts"] == 1
        )

        check(
            "Consecutive failure limit reached",
            worker_summary["consecutive_failures"] == 3
        )

        check(
            "Recovery exhaustion detected",
            worker_summary["recovery_exhausted"]
            and worker_summary["state"] == "EXHAUSTED"
        )

        check(
            "No successful worker computations",
            worker_summary["total_completions"] == 0
        )

        check(
            "Exactly three pool replacements",
            worker_summary["generation"] == 3
            and sum(
                row["status"] == "RECOVERY_STARTED"
                for row in worker_events
            ) == 3
            and sum(
                row["status"] == "RECOVERY_COMPLETED"
                for row in worker_events
            ) == 3
        )

        check(
            "Only two recoveries enable fresh planning",
            counts["WORKER_RECOVERED"] == 2
        )

        check(
            "No worker management failure",
            worker_summary["fatal_error"] is None
            and not any(
                row["status"] == "RECOVERY_FAILED"
                for row in worker_events
            )
        )

        check(
            "All three injected faults executed",
            [
                (row["request_id"], row["mode"])
                for row in process_records
            ] == [
                (1, "STALL"),
                (2, "EXCEPTION"),
                (3, "CRASH")
            ]
        )

        check(
            "Each failed request used a different process",
            len({
                row["pid"]
                for row in process_records
            }) == 3
        )

        check(
            "Every retry used a fresh navigation snapshot",
            all(
                first["source_time"] < second["source_time"]
                for first, second in zip(
                    process_records,
                    process_records[1:]
                )
            )
        )

        failure_events = [
            row
            for row in worker_events
            if row["status"] in ("TIMEOUT", "ERROR")
        ]

        expected_failures = [
            (1, "TIMEOUT", "Hard worker timeout exceeded"),
            (2, "ERROR", "Intentional MPC pipeline exception"),
            (3, "ERROR", "BrokenProcessPool")
        ]

        check(
            "All failure classifications verified",
            len(failure_events) == 3
            and all(
                event["request_id"] == rid
                and event["status"] == status
                and reason in event["reason"]
                for event, (rid, status, reason) in zip(
                    failure_events,
                    expected_failures
                )
            )
        )

        degraded_events = [
            event
            for event in events
            if event["status"] == "DEGRADED"
        ]

        check(
            "Supervisor entered degraded mode exactly once",
            len(degraded_events) == 1
        )

        degraded_at = degraded_events[0]["time_s"]

        check(
            "No new requests after recovery exhaustion",
            not any(
                event["status"] == "SUBMITTED"
                and event["time_s"] >= degraded_at
                for event in events
            )
        )

        check(
            "Navigation continued during recovery",
            recovery_steps > 0
        )

        check(
            "Navigation continued in degraded mode",
            degraded_steps > 0
            and degraded_seconds > 0
        )

        check(
            "Degraded navigation persisted until termination",
            all(
                row["supervisor_state"] == "DEGRADED"
                for row in steps
                if row["time_s"] >= degraded_at
            )
        )

        check(
            "Original navigation route preserved",
            tuple(active.legs) == original_legs
        )

        check(
            "Mission completed after entering degraded mode",
            result["time_s"] > degraded_at
            and result["status"] == "SUCCESS"
        )

        check(
            "All three failure latencies recorded",
            [
                row["request_id"]
                for row in latency_history
            ] == [1, 2, 3]
        )

        check(
            "All failed computations excluded from learning",
            all(
                not row["included"]
                for row in latency_history
            )
        )

        check(
            "Prediction horizon remained unchanged",
            all(
                math.isclose(
                    row["previous_horizon_s"],
                    5.,
                    rel_tol=0.,
                    abs_tol=1e-10
                )
                and math.isclose(
                    row["next_horizon_s"],
                    5.,
                    rel_tol=0.,
                    abs_tol=1e-10
                )
                for row in latency_history
            )
        )

        check(
            "No outstanding worker request remains",
            not worker_summary["busy"]
            and worker_summary["request_id"] is None
            and outstanding is None
        )

    else:

        check(
            "Exactly one injected worker failure",
            worker_summary["total_failures"] == 1
        )

        check(
            "Correct failure classification",
            counts["WORKER_TIMEOUT"]
            == int(scenario == "stall")
            and counts["WORKER_ERROR"]
            == int(scenario != "stall")
            and worker_summary["total_timeouts"]
            == int(scenario == "stall")
        )

        check(
            "Failure belongs to first request",
            failed_ids == {1}
        )

        check(
            "Actual injected fault executed in child process",
            any(
                row["request_id"] == 1
                and row["mode"] == fault_mode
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
            "Exactly one replacement generation",
            worker_summary["generation"] == 1
        )

        failure_events = [
            event
            for event in worker_events
            if event["status"] in (
                "TIMEOUT",
                "ERROR"
            )
        ]

        check(
            "Exactly one recorded failure event",
            len(failure_events) == 1
        )

        failure_reason = failure_events[0]["reason"]

        expected_reason = {
            "stall": "Hard worker timeout exceeded",
            "exception": "Intentional MPC pipeline exception",
            "crash": "BrokenProcessPool"
        }[scenario]

        check(
            "Specific injected failure reason verified",
            expected_reason in failure_reason
        )

        check(
            "Exactly one completed pool replacement",
            sum(
                event["status"] == "RECOVERY_COMPLETED"
                for event in worker_events
            ) == 1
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

        failed_process = next(
            row
            for row in process_records
            if row["request_id"] == 1
        )

        recovered_processes = [
            row
            for row in process_records
            if row["request_id"] in accepted_ids
            and row["request_id"] > 1
        ]

        check(
            "Replacement process has a different PID",
            bool(recovered_processes)
            and all(
                row["pid"] != failed_process["pid"]
                for row in recovered_processes
            )
        )

        check(
            "Accepted replacement uses fresh snapshot",
            all(
                row["source_time"]
                > failed_process["source_time"]
                for row in recovered_processes
            )
        )

        check(
            "Accepted replacement executes normal MPC",
            all(
                row["mode"] == "NORMAL"
                for row in recovered_processes
            )
        )

        check(
            "Failure latency explicitly excluded",
            any(
                row["request_id"] == 1
                and row["worker_status"] == expected_worker_status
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
        choices=(
            "nominal",
            "stall",
            "exception",
            "crash",
            "exhaustion",
            "both",
            "all"
        ),
        default="nominal"
    )

    args = parser.parse_args()

    if args.scenario == "all":

        scenarios = (
            "nominal",
            "stall",
            "exception",
            "crash",
            "exhaustion"
        )

    elif args.scenario == "both":

        scenarios = (
            "nominal",
            "stall"
        )

    else:

        scenarios = (
            args.scenario,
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
