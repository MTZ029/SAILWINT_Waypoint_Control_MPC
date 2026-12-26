
"""Process recovery tests with intentional fault injection."""

from dataclasses import dataclass, replace
from multiprocessing import freeze_support
from time import perf_counter, sleep

import os

from recoverable_process_worker import (
    RecoverableProcessWorker
)

from worker_timeout_policy import (
    WorkerTimeoutParameters
)


@dataclass(frozen=True)
class TestJob:

    request_id: int

    mission_version: int = 1

    forecast_revision: int = 0

    mode: str = "NORMAL"

    value: int = 10


def test_task(job):

    if job.mode == "STALL":

        sleep(120.)

    elif job.mode == "EXCEPTION":

        raise RuntimeError(
            "Intentional worker exception"
        )

    elif job.mode == "CRASH":

        os._exit(17)

    result = dict(
        request_id=job.request_id,
        mission_version=job.mission_version,
        forecast_revision=job.forecast_revision,
        status="READY",
        value=job.value * 2,
        pid=os.getpid()
    )

    if job.mode == "WRONG_ID":

        result["request_id"] = 999

    return result


def check(name, condition):

    assert condition, name

    print(name + ": PASSED", flush=True)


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

            return result, ticks, maximum_poll

        sleep(.01)

    raise AssertionError(
        "No worker result within test deadline"
    )


def wait_available(worker, timeout=20.):

    start = perf_counter()

    maximum_poll = 0.

    while perf_counter() - start < timeout:

        tick = perf_counter()

        worker.poll()

        maximum_poll = max(
            maximum_poll,
            perf_counter() - tick
        )

        if worker.can_submit():

            return maximum_poll

        if worker.state == "EXHAUSTED":

            raise AssertionError(
                worker.get_summary()
            )

        sleep(.01)

    raise AssertionError(
        "Worker recovery did not complete"
    )


def expect_unavailable(worker, job):

    try:

        worker.submit(job)

    except RuntimeError:

        return True

    return False


def main():

    parameters = WorkerTimeoutParameters(
        hard_timeout_s=3.,
        retry_delay_s=.2,
        maximum_consecutive_recoveries=3
    )

    poll_times = []

    job = TestJob(request_id=1)

    with RecoverableProcessWorker(
        test_task,
        parameters
    ) as worker:

        check(
            "Initial worker availability",
            worker.state == "IDLE"
        )

        # Normal independent execution.

        worker.submit(job)

        check(
            "Overlapping submission rejected",
            expect_unavailable(
                worker,
                replace(job, request_id=2)
            )
        )

        result, ticks, maximum = wait_result(
            worker
        )

        poll_times.append(maximum)

        check(
            "Normal independent process execution",
            result["status"] == "READY"
            and result["value"] == 20
            and result["pid"] != os.getpid()
            and result["worker_generation"] == 0
        )

        # Deliberately stall the process.

        worker.submit(
            replace(
                job,
                request_id=2,
                mode="STALL"
            )
        )

        result, ticks, maximum = wait_result(
            worker
        )

        poll_times.append(maximum)

        check(
            "Stalled process timeout detected",
            result["status"] == "TIMEOUT"
            and result["request_id"] == 2
            and result["latency_seconds"] >= 3.
        )

        check(
            "Timeout identity preserved",
            result["mission_version"] == 1
            and result["forecast_revision"] == 0
        )

        check(
            "Recovery initiated",
            result["recovery_started"]
            and worker.state == "RECOVERING"
        )

        check(
            "Main polling loop continued during stall",
            ticks >= 20
        )

        check(
            "Submission blocked during recovery",
            expect_unavailable(
                worker,
                replace(job, request_id=3)
            )
            or worker.state == "RUNNING"
        )

        poll_times.append(
            wait_available(worker)
        )

        check(
            "Replacement pool available",
            worker.generation == 1
            and worker.state == "IDLE"
        )

        worker.submit(
            replace(
                job,
                request_id=3,
                mission_version=2,
                forecast_revision=1,
                value=25
            )
        )

        result, _, maximum = wait_result(
            worker
        )

        poll_times.append(maximum)

        check(
            "Successful computation after timeout",
            result["status"] == "READY"
            and result["request_id"] == 3
            and result["value"] == 50
            and result["worker_generation"] == 1
        )

        check(
            "New mission and forecast identity preserved",
            result["mission_version"] == 2
            and result["forecast_revision"] == 1
        )

        check(
            "Successful result resets failure streak",
            worker.watchdog.consecutive_failures == 0
        )

        # Inject an ordinary Python exception.

        worker.submit(
            replace(
                job,
                request_id=4,
                mode="EXCEPTION"
            )
        )

        result, _, maximum = wait_result(
            worker
        )

        poll_times.append(maximum)

        check(
            "Worker exception propagated",
            result["status"] == "ERROR"
            and result["request_id"] == 4
        )

        poll_times.append(
            wait_available(worker)
        )

        check(
            "Recovery after Python exception",
            worker.generation == 2
        )

        # Abrupt process termination.

        worker.submit(
            replace(
                job,
                request_id=5,
                mode="CRASH"
            )
        )

        result, _, maximum = wait_result(
            worker
        )

        poll_times.append(maximum)

        check(
            "Abrupt process crash detected",
            result["status"] == "ERROR"
            and result["request_id"] == 5
        )

        poll_times.append(
            wait_available(worker)
        )

        check(
            "Recovery after process crash",
            worker.generation == 3
        )

        # Invalid result identity.

        worker.submit(
            replace(
                job,
                request_id=6,
                mode="WRONG_ID"
            )
        )

        result, _, maximum = wait_result(
            worker
        )

        poll_times.append(maximum)

        check(
            "Invalid result identity rejected",
            result["status"] == "ERROR"
            and result["request_id"] == 6
        )

        start = perf_counter()

        while worker.state == "RECOVERING":

            worker.poll()

            if perf_counter() - start > 20.:

                raise AssertionError(
                    "Final recovery timeout"
                )

            sleep(.01)

        check(
            "Consecutive failure limit enforced",
            worker.state == "EXHAUSTED"
            and worker.watchdog.consecutive_failures == 3
        )

        check(
            "Exhausted worker rejects new requests",
            expect_unavailable(
                worker,
                replace(job, request_id=7)
            )
        )

        summary = worker.get_summary()

        check(
            "Historical failure counts preserved",
            summary["total_timeouts"] == 1
            and summary["total_failures"] == 4
            and summary["total_completions"] == 2
        )

        print("\nWorker summary:", summary)

        print(
            "Maximum observed poll duration:",
            max(poll_times),
            "seconds"
        )

    check(
        "Worker closed",
        worker.state == "CLOSED"
    )

    # Shutdown with an outstanding stalled computation.

    worker = RecoverableProcessWorker(
        test_task,
        parameters
    )

    worker.submit(
        replace(
            job,
            request_id=8,
            mode="STALL"
        )
    )

    sleep(.5)

    start = perf_counter()

    worker.close()

    shutdown_seconds = perf_counter() - start

    check(
        "Shutdown terminates outstanding computation",
        worker.state == "CLOSED"
        and shutdown_seconds < 10.
    )

    worker.close()

    check(
        "Repeated shutdown is harmless",
        worker.state == "CLOSED"
    )

    print(
        "Stalled worker shutdown duration:",
        shutdown_seconds,
        "seconds"
    )

    print(
        "\nALL RECOVERABLE PROCESS WORKER TESTS PASSED"
    )


if __name__ == "__main__":

    freeze_support()

    main()
