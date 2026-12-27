import multiprocessing as mp
import threading
import tempfile
import os

from pathlib import Path
from types import SimpleNamespace
from time import monotonic, sleep

import psutil

from recoverable_process_worker import (
    RecoverableProcessWorker
)

from worker_timeout_policy import (
    WorkerTimeoutParameters
)


checks = []


def check(condition, description):

    if not condition:
        raise AssertionError(description)

    checks.append(description)

    print("PASS |", description)


def process_task(job):

    marker = Path(job.marker)

    temporary = marker.with_suffix(".tmp")

    temporary.write_text(
        str(os.getpid()),
        encoding="utf-8"
    )

    os.replace(temporary, marker)

    if job.stall:

        while True:
            sleep(.05)

    return {
        "request_id": job.request_id,
        "status": "SUCCESS",
        "value": job.value,
        "pid": os.getpid()
    }


def make_job(
    request_id,
    marker,
    stall=True,
    value=42
):

    return SimpleNamespace(
        request_id=request_id,
        marker=str(marker),
        stall=stall,
        value=value
    )


def wait_until(
    predicate,
    timeout=15.,
    action=None
):

    deadline = monotonic() + timeout

    while monotonic() < deadline:

        if action is not None:
            action()

        if predicate():
            return

        sleep(.01)

    raise TimeoutError("Condition not reached")


def identify_process(marker):

    wait_until(marker.exists)

    pid = int(
        marker.read_text(
            encoding="utf-8"
        )
    )

    process = psutil.Process(pid)

    return process


def process_gone(process):

    try:

        return (
            not process.is_running()
            or process.status() == psutil.STATUS_ZOMBIE
        )

    except psutil.NoSuchProcess:

        return True


def verify_process_exit(process):

    wait_until(
        lambda: process_gone(process),
        timeout=5.
    )

    return process_gone(process)


def main():

    initial_children = {
        child.pid
        for child in mp.active_children()
    }

    initial_threads = {
        thread.ident
        for thread in threading.enumerate()
    }

    with tempfile.TemporaryDirectory(
        prefix="sailwint_optimizer_test_"
    ) as directory:

        root = Path(directory)

        print(
            "\nEXPERIMENT A: Active process shutdown"
        )

        worker = RecoverableProcessWorker(
            process_task
        )

        try:

            marker = root / "active_a.pid"

            worker.submit(
                make_job(1, marker)
            )

            process = identify_process(marker)

            print("ACTIVE PID:", process.pid)

            check(
                process.pid != os.getpid(),
                "Actual separate optimizer process"
            )

            check(
                process.is_running(),
                "Optimizer process alive"
            )

            check(
                worker.state == "RUNNING",
                "RUNNING published"
            )

            check(
                worker._future is not None
                and not worker._future.done(),
                "Optimization genuinely outstanding"
            )

            manager_thread = (
                worker._pool._executor_manager_thread
            )

            started = monotonic()

            closed = worker.close(timeout=5.)

            elapsed = monotonic() - started

            print("ACTIVE CLOSE TIME:", elapsed)

            check(
                closed is True,
                "Active optimizer shutdown confirmed"
            )

            check(
                elapsed < 6.,
                "Shutdown within observation budget"
            )

            check(
                verify_process_exit(process),
                "Actual optimizer process terminated"
            )

            check(
                not manager_thread.is_alive(),
                "Process executor manager terminated"
            )

            check(
                worker.state == "CLOSED",
                "CLOSED published"
            )

            check(
                worker._future is None,
                "Outstanding future released"
            )

            check(
                worker._job is None,
                "Outstanding job released"
            )

            check(
                not worker.watchdog.busy,
                "Watchdog request cleared"
            )

            check(
                worker.poll() is None,
                "No obsolete optimizer result"
            )

            check(
                worker.close(timeout=0.) is True,
                "Repeated shutdown idempotent"
            )

        finally:

            worker.close()

        print(
            "\nEXPERIMENT B: Close during real recovery"
        )

        worker = RecoverableProcessWorker(
            process_task,
            WorkerTimeoutParameters(
                hard_timeout_s=3.,
                retry_delay_s=.1,
                maximum_consecutive_recoveries=3
            )
        )

        try:

            marker = root / "recovery_b.pid"

            worker.submit(
                make_job(1, marker)
            )

            process = identify_process(marker)

            print("RECOVERY PID:", process.pid)

            check(
                process.is_running(),
                "Stalled optimizer genuinely running"
            )

            result = None

            deadline = monotonic() + 15.

            while monotonic() < deadline:

                result = worker.poll()

                if result is not None:
                    break

                sleep(.01)

            check(
                result is not None,
                "Timeout result received"
            )

            check(
                result["status"] == "TIMEOUT",
                "Genuine hard timeout detected"
            )

            check(
                result["request_id"] == 1,
                "Timeout request identity preserved"
            )

            check(
                worker.state == "RECOVERING",
                "Recovery outstanding"
            )

            check(
                worker._recovery is not None,
                "Recovery future retained"
            )

            check(
                worker._recovery_pool is not None,
                "Original pool ownership retained"
            )

            started = monotonic()

            closed = worker.close(timeout=5.)

            elapsed = monotonic() - started

            print("RECOVERY CLOSE TIME:", elapsed)

            check(
                closed is True,
                "Shutdown during recovery succeeds"
            )

            check(
                elapsed < 6.,
                "Recovery shutdown within budget"
            )

            check(
                verify_process_exit(process),
                "Timed-out process actually terminated"
            )

            check(
                worker._recovery is None,
                "Recovery future released"
            )

            check(
                worker._recovery_pool is None,
                "Old process pool released"
            )

            check(
                worker._pool is None,
                "Replacement process pool released"
            )

            check(
                worker.state == "CLOSED",
                "Recovery shutdown confirms CLOSED"
            )

            check(
                worker.poll() is None,
                "Timed-out result cannot reappear"
            )

        finally:

            worker.close()

        print(
            "\nEXPERIMENT C: Genuine recovery and reuse"
        )

        worker = RecoverableProcessWorker(
            process_task,
            WorkerTimeoutParameters(
                hard_timeout_s=3.,
                retry_delay_s=.1,
                maximum_consecutive_recoveries=3
            )
        )

        try:

            marker = root / "old_c.pid"

            worker.submit(
                make_job(1, marker)
            )

            old_process = identify_process(marker)

            result = None

            deadline = monotonic() + 15.

            while monotonic() < deadline:

                result = worker.poll()

                if result is not None:
                    break

                sleep(.01)

            check(
                result is not None
                and result["status"] == "TIMEOUT",
                "Original computation timed out"
            )

            wait_until(
                worker.can_submit,
                action=worker.poll
            )

            check(
                worker.state == "IDLE",
                "Recovered worker available"
            )

            check(
                worker.generation == 1,
                "Worker generation incremented"
            )

            check(
                verify_process_exit(old_process),
                "Old generation process terminated"
            )

            check(
                worker._recovery_pool is None,
                "Old pool released after recovery"
            )

            marker = root / "new_c.pid"

            worker.submit(
                make_job(
                    2,
                    marker,
                    stall=False,
                    value=123
                )
            )

            new_process = identify_process(marker)

            print("OLD PID:", old_process.pid)
            print("NEW PID:", new_process.pid)

            check(
                new_process.pid != old_process.pid
                or new_process.create_time()
                != old_process.create_time(),
                "Fresh optimizer process created"
            )

            result = None

            deadline = monotonic() + 15.

            while monotonic() < deadline:

                result = worker.poll()

                if result is not None:
                    break

                sleep(.01)

            check(
                result is not None,
                "Fresh result received"
            )

            check(
                result["status"] == "SUCCESS",
                "Fresh computation succeeds"
            )

            check(
                result["request_id"] == 2,
                "Fresh request identity preserved"
            )

            check(
                result["value"] == 123,
                "Fresh computation payload preserved"
            )

            check(
                result["worker_generation"] == 1,
                "Fresh generation identity preserved"
            )

            check(
                worker.poll() is None,
                "Result consumed exactly once"
            )

            check(
                worker.close(timeout=5.) is True,
                "Recovered optimizer closes"
            )

            check(
                verify_process_exit(new_process),
                "Replacement process terminated"
            )

            check(
                worker.state == "CLOSED",
                "Recovered worker safely CLOSED"
            )

        finally:

            worker.close()

        print(
            "\nEXPERIMENT D: Repeated active shutdown"
        )

        for cycle in range(3):

            worker = RecoverableProcessWorker(
                process_task
            )

            try:

                marker = root / f"cycle_{cycle}.pid"

                worker.submit(
                    make_job(1, marker)
                )

                process = identify_process(marker)

                print(
                    "CYCLE:",
                    cycle + 1,
                    "PID:",
                    process.pid
                )

                check(
                    process.is_running(),
                    f"Cycle {cycle + 1}: process alive"
                )

                check(
                    worker.close(timeout=5.) is True,
                    f"Cycle {cycle + 1}: close confirmed"
                )

                check(
                    verify_process_exit(process),
                    f"Cycle {cycle + 1}: process gone"
                )

                check(
                    worker.state == "CLOSED",
                    f"Cycle {cycle + 1}: CLOSED"
                )

                check(
                    worker._cleanup_thread is None,
                    f"Cycle {cycle + 1}: cleanup released"
                )

            finally:

                worker.close()

    print("\nEXPERIMENT E: Final resource verification")

    final_children = {
        child.pid
        for child in mp.active_children()
    }

    final_threads = {
        thread.ident
        for thread in threading.enumerate()
    }

    print(
        "ADDITIONAL CHILDREN:",
        final_children - initial_children
    )

    print(
        "ADDITIONAL THREADS:",
        final_threads - initial_threads
    )

    check(
        not final_children - initial_children,
        "No additional multiprocessing children"
    )

    check(
        not final_threads - initial_threads,
        "No additional threads"
    )

    assert len(checks) == 61, len(checks)

    print(
        f"\nGENUINE OPTIMIZER CHECKS PASSED: "
        f"{len(checks)}/61"
    )


if __name__ == "__main__":

    mp.freeze_support()

    main()
