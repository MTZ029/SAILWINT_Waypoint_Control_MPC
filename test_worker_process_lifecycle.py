
"""Independent OS-level process lifecycle verification.

Simulation-only diagnostic tests.
psutil is used exclusively for testing.
"""

from dataclasses import dataclass, replace
from multiprocessing import freeze_support
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter, sleep

import json
import os
import psutil

from recoverable_process_worker import (
    RecoverableProcessWorker
)

from worker_timeout_policy import (
    WorkerTimeoutParameters
)


@dataclass(frozen=True)
class LifecycleJob:

    request_id: int

    marker_path: str

    mission_version: int = 1

    forecast_revision: int = 0

    mode: str = "NORMAL"


def lifecycle_task(job):

    process = psutil.Process(os.getpid())

    identity = dict(
        pid=process.pid,
        creation_time=process.create_time()
    )

    # Publish process identity before deliberately
    # entering a stalled computation.

    marker = Path(job.marker_path)

    temporary = marker.with_suffix(".tmp")

    temporary.write_text(
        json.dumps(identity),
        encoding="utf-8"
    )

    temporary.replace(marker)

    if job.mode == "STALL":

        sleep(120.)

    elif job.mode == "CRASH":

        os._exit(17)

    return dict(
        request_id=job.request_id,
        mission_version=job.mission_version,
        forecast_revision=job.forecast_revision,
        status="READY",
        **identity
    )


def check(name, condition):

    assert condition, name

    print(name + ": PASSED", flush=True)


def process_alive(identity):

    try:

        process = psutil.Process(
            identity["pid"]
        )

        return (
            process.is_running()
            and process.create_time()
            == identity["creation_time"]
        )

    except psutil.NoSuchProcess:

        return False


def wait_marker(path, timeout=10.):

    start = perf_counter()

    path = Path(path)

    while perf_counter() - start < timeout:

        if path.exists():

            return json.loads(
                path.read_text(
                    encoding="utf-8"
                )
            )

        sleep(.01)

    raise AssertionError(
        "Worker process identity not received"
    )


def wait_result(worker, timeout=20.):

    start = perf_counter()

    maximum_poll = 0.

    ticks = 0

    while perf_counter() - start < timeout:

        tick = perf_counter()

        result = worker.poll()

        maximum_poll = max(
            maximum_poll,
            perf_counter() - tick
        )

        ticks += 1

        if result is not None:

            return result, maximum_poll, ticks

        sleep(.01)

    raise AssertionError(
        "Worker result not received"
    )


def wait_process_exit(identity, timeout=10.):

    start = perf_counter()

    while perf_counter() - start < timeout:

        if not process_alive(identity):

            return perf_counter() - start

        sleep(.01)

    raise AssertionError(
        f"Process still alive: {identity}"
    )


def wait_recovery(worker, identity, timeout=20.):

    start = perf_counter()

    maximum_poll = 0.

    exit_observed = None

    while perf_counter() - start < timeout:

        tick = perf_counter()

        result = worker.poll()

        maximum_poll = max(
            maximum_poll,
            perf_counter() - tick
        )

        assert result is None, (
            "Unexpected stale result"
        )

        if (
            exit_observed is None
            and not process_alive(identity)
        ):

            exit_observed = (
                perf_counter() - start
            )

        if worker.can_submit():

            check(
                "Old process exited before retry availability",
                not process_alive(identity)
            )

            return dict(
                recovery_seconds=(
                    perf_counter() - start
                ),
                exit_observed_seconds=exit_observed,
                maximum_poll_seconds=maximum_poll
            )

        if worker.state == "EXHAUSTED":

            raise AssertionError(
                worker.get_summary()
            )

        sleep(.01)

    raise AssertionError(
        "Recovery did not complete"
    )


def main():

    parameters = WorkerTimeoutParameters(
        hard_timeout_s=5.,
        retry_delay_s=.2,
        maximum_consecutive_recoveries=3
    )

    poll_times = []

    with TemporaryDirectory(
        prefix="sailwint_lifecycle_"
    ) as directory:

        root = Path(directory)

        job = LifecycleJob(
            request_id=1,
            marker_path=str(root / "job1.json")
        )

        with RecoverableProcessWorker(
            lifecycle_task,
            parameters
        ) as worker:

            # Test 1: Identify the original process.

            worker.submit(job)

            result, maximum, _ = wait_result(
                worker
            )

            poll_times.append(maximum)

            original = wait_marker(
                job.marker_path
            )

            check(
                "Original worker computation successful",
                result["status"] == "READY"
            )

            check(
                "Original worker is independent",
                original["pid"] != os.getpid()
            )

            check(
                "Original worker process exists",
                process_alive(original)
            )

            print(
                "Original process:",
                original
            )

            # Test 2: Stall the existing process.

            stalled = replace(
                job,
                request_id=2,
                marker_path=str(
                    root / "job2.json"
                ),
                mode="STALL"
            )

            worker.submit(stalled)

            stalled_identity = wait_marker(
                stalled.marker_path
            )

            check(
                "Stalled task uses original process",
                stalled_identity == original
            )

            check(
                "Stalled process confirmed alive",
                process_alive(stalled_identity)
            )

            result, maximum, ticks = wait_result(
                worker
            )

            poll_times.append(maximum)

            check(
                "Stalled process produces timeout",
                result["status"] == "TIMEOUT"
                and result["request_id"] == 2
            )

            check(
                "Polling continued during stalled computation",
                ticks >= 20
            )

            # Test 3: Verify actual process termination.

            recovery = wait_recovery(
                worker,
                stalled_identity
            )

            poll_times.append(
                recovery["maximum_poll_seconds"]
            )

            check(
                "Original process no longer running",
                not process_alive(original)
            )

            check(
                "Replacement generation available",
                worker.generation == 1
            )

            print(
                "Timeout recovery diagnostics:",
                recovery
            )

            # Test 4: Execute on the replacement process.

            replacement = replace(
                job,
                request_id=3,
                marker_path=str(
                    root / "job3.json"
                ),
                mission_version=2,
                forecast_revision=1
            )

            worker.submit(replacement)

            result, maximum, _ = wait_result(
                worker
            )

            poll_times.append(maximum)

            new_identity = wait_marker(
                replacement.marker_path
            )

            check(
                "Replacement process computation successful",
                result["status"] == "READY"
                and result["worker_generation"] == 1
            )

            check(
                "Replacement process has new identity",
                new_identity != original
            )

            check(
                "Replacement process is alive",
                process_alive(new_identity)
            )

            check(
                "Original and replacement do not coexist",
                not process_alive(original)
                and process_alive(new_identity)
            )

            check(
                "Replacement request identity preserved",
                result["request_id"] == 3
                and result["mission_version"] == 2
                and result["forecast_revision"] == 1
            )

            print(
                "Replacement process:",
                new_identity
            )

            # Test 5: Abrupt process crash.

            crash = replace(
                job,
                request_id=4,
                marker_path=str(
                    root / "job4.json"
                ),
                mode="CRASH"
            )

            worker.submit(crash)

            result, maximum, _ = wait_result(
                worker
            )

            poll_times.append(maximum)

            crashed_identity = wait_marker(
                crash.marker_path
            )

            check(
                "Crash occurred in replacement process",
                crashed_identity == new_identity
            )

            check(
                "Abrupt crash correctly detected",
                result["status"] == "ERROR"
                and result["request_id"] == 4
            )

            recovery = wait_recovery(
                worker,
                crashed_identity
            )

            poll_times.append(
                recovery["maximum_poll_seconds"]
            )

            check(
                "Crashed process no longer running",
                not process_alive(crashed_identity)
            )

            check(
                "Second replacement generation available",
                worker.generation == 2
            )

            print(
                "Crash recovery diagnostics:",
                recovery
            )

            # Test 6: Confirm successful computation
            # after abrupt process failure.

            final_job = replace(
                job,
                request_id=5,
                marker_path=str(
                    root / "job5.json"
                )
            )

            worker.submit(final_job)

            result, maximum, _ = wait_result(
                worker
            )

            poll_times.append(maximum)

            final_identity = wait_marker(
                final_job.marker_path
            )

            check(
                "Successful computation after process crash",
                result["status"] == "READY"
                and result["worker_generation"] == 2
            )

            check(
                "Second replacement has distinct identity",
                final_identity != original
                and final_identity != new_identity
            )

        # Context-manager shutdown completed.

        exit_delay = wait_process_exit(
            final_identity
        )

        check(
            "Normal shutdown terminates worker process",
            not process_alive(final_identity)
        )

        print(
            "Normal shutdown exit observation:",
            exit_delay,
            "seconds"
        )

        # Test 7: Close while a task is stalled.

        shutdown_job = replace(
            job,
            request_id=6,
            marker_path=str(
                root / "job6.json"
            ),
            mode="STALL"
        )

        with RecoverableProcessWorker(
            lifecycle_task,
            parameters
        ) as worker:

            worker.submit(shutdown_job)

            shutdown_identity = wait_marker(
                shutdown_job.marker_path
            )

            check(
                "Shutdown test process confirmed alive",
                process_alive(shutdown_identity)
            )

            start = perf_counter()

            worker.close()

            close_seconds = (
                perf_counter() - start
            )

            exit_delay = wait_process_exit(
                shutdown_identity
            )

            total_exit_seconds = (
                perf_counter() - start
            )

            check(
                "Stalled shutdown process actually exited",
                not process_alive(shutdown_identity)
            )

            check(
                "Worker reports closed state",
                worker.state == "CLOSED"
            )

            worker.close()

            check(
                "Repeated shutdown remains harmless",
                worker.state == "CLOSED"
            )

            print(
                "Shutdown call duration:",
                close_seconds,
                "seconds"
            )

            print(
                "Additional exit observation delay:",
                exit_delay,
                "seconds"
            )

            print(
                "Total shutdown-to-exit observation:",
                total_exit_seconds,
                "seconds"
            )

        identities = (
            original,
            new_identity,
            final_identity,
            shutdown_identity
        )

        check(
            "No tested worker processes remain alive",
            all(
                not process_alive(identity)
                for identity in identities
            )
        )

    print(
        "\nMaximum observed polling duration:",
        max(poll_times),
        "seconds"
    )

    print(
        "\nALL WORKER PROCESS LIFECYCLE TESTS PASSED"
    )


if __name__ == "__main__":

    freeze_support()

    main()
