import multiprocessing as mp
import threading

from types import SimpleNamespace
from time import monotonic

import recoverable_process_worker as module

from recoverable_process_worker import (
    RecoverableProcessWorker
)


checks = []


def check(condition, description):

    if not condition:

        raise AssertionError(description)

    checks.append(description)

    print("PASS |", description)


def dummy_task(job):

    return {
        "request_id": job.request_id,
        "status": "SUCCESS"
    }


def main():

    initial_children = {
        child.pid
        for child in mp.active_children()
    }

    initial_threads = {
        thread.ident
        for thread in threading.enumerate()
    }

    print("\nEXPERIMENT A: Idle optimizer shutdown")

    worker = RecoverableProcessWorker(dummy_task)

    check(
        worker.state == "IDLE",
        "Initially IDLE"
    )

    check(
        worker.close(timeout=5.) is True,
        "Idle shutdown succeeds"
    )

    check(
        worker.state == "CLOSED",
        "CLOSED after cleanup"
    )

    check(
        worker._pool is None,
        "Process pool ownership released"
    )

    check(
        worker._cleanup_thread is None,
        "Cleanup thread released"
    )

    check(
        worker.close(timeout=0.) is True,
        "Repeated shutdown idempotent"
    )

    print("\nEXPERIMENT B: Stalled recovery shutdown")

    entered = threading.Event()
    release = threading.Event()

    original_replace = module.replace_process_pool

    worker = RecoverableProcessWorker(dummy_task)

    old_pool = worker._pool

    def gated_recovery(pool):

        entered.set()

        if not release.wait(timeout=15.):

            raise RuntimeError(
                "Recovery gate expired"
            )

        return original_replace(pool)

    try:

        module.replace_process_pool = gated_recovery

        worker._begin_recovery(
            request_id=1,
            reason="Injected stalled recovery"
        )

        check(
            entered.wait(timeout=5.),
            "Recovery thread entered"
        )

        check(
            worker.state == "RECOVERING",
            "RECOVERING published"
        )

        recovery = worker._recovery

        check(
            recovery is not None,
            "Recovery future owned"
        )

        check(
            worker._recovery_pool is old_pool,
            "Original pool ownership retained"
        )

        started = monotonic()

        result = worker.close(timeout=.25)

        elapsed = monotonic() - started

        print("SHUTDOWN ATTEMPT TIME:", elapsed)

        check(
            result is False,
            "Incomplete shutdown explicitly reported"
        )

        check(
            elapsed < 1.,
            "Shutdown returns within observation budget"
        )

        check(
            worker.state == "CLOSING",
            "CLOSING published"
        )

        check(
            not worker._closed,
            "No premature CLOSED"
        )

        check(
            worker._recovery is recovery,
            "Recovery future retained"
        )

        check(
            not recovery.done(),
            "Recovery genuinely unfinished"
        )

        check(
            worker._recovery_pool is old_pool,
            "Old process pool retained during shutdown"
        )

        check(
            not worker.can_submit(),
            "New optimization unavailable"
        )

        try:

            worker.submit(
                SimpleNamespace(request_id=2)
            )

        except RuntimeError:

            rejected = True

        else:

            rejected = False

        check(
            rejected,
            "New optimization request rejected"
        )

        check(
            worker.poll() is None,
            "No optimizer result during shutdown"
        )

        cleanup_thread = worker._cleanup_thread

        check(
            cleanup_thread is not None
            and cleanup_thread.is_alive(),
            "Cleanup operation still owned"
        )

        check(
            worker.close(timeout=0.) is False,
            "Immediate retry reports incomplete cleanup"
        )

        check(
            worker._cleanup_thread is cleanup_thread,
            "No duplicate cleanup thread"
        )

        print("RELEASING RECOVERY GATE")

        release.set()

        check(
            worker.close(timeout=10.) is True,
            "Explicit shutdown retry succeeds"
        )

        check(
            worker.state == "CLOSED",
            "CLOSED after confirmed cleanup"
        )

        check(
            worker._recovery is None,
            "Recovery future released"
        )

        check(
            worker._recovery_pool is None,
            "Original process pool released"
        )

        check(
            worker._pool is None,
            "Replacement process pool released"
        )

        check(
            not cleanup_thread.is_alive(),
            "Cleanup thread terminated"
        )

        check(
            worker.close(timeout=0.) is True,
            "Final shutdown idempotent"
        )

    finally:

        release.set()

        module.replace_process_pool = original_replace

        worker.close()

    print("\nEXPERIMENT C: Recovery failure")

    worker = RecoverableProcessWorker(dummy_task)

    old_pool = worker._pool

    def failed_recovery(pool):

        raise RuntimeError(
            "Injected recovery failure"
        )

    try:

        module.replace_process_pool = failed_recovery

        worker._begin_recovery(
            request_id=1,
            reason="Recovery failure experiment"
        )

        try:

            worker._recovery.result(timeout=5.)

        except RuntimeError:

            pass

        worker.poll()

        check(
            worker.state == "EXHAUSTED",
            "Recovery failure published"
        )

        check(
            "Injected recovery failure"
            in worker._fatal_error,
            "Recovery failure reason retained"
        )

        check(
            worker._recovery_pool is old_pool,
            "Failed recovery retains old pool"
        )

        check(
            worker.close(timeout=5.) is True,
            "Failed recovery cleanup succeeds"
        )

        check(
            worker._recovery_pool is None,
            "Failed recovery pool released"
        )

        check(
            worker.state == "CLOSED",
            "Failed worker safely closed"
        )

    finally:

        module.replace_process_pool = original_replace

        worker.close()

    print("\nEXPERIMENT D: Invalid shutdown budgets")

    worker = RecoverableProcessWorker(dummy_task)

    try:

        for value in (
            -1.,
            float("nan"),
            float("inf"),
            True,
            "invalid"
        ):

            try:

                worker.close(timeout=value)

            except ValueError:

                rejected = True

            else:

                rejected = False

            check(
                rejected,
                f"Invalid timeout rejected: {value!r}"
            )

        check(
            worker.state == "IDLE",
            "Invalid timeout does not change lifecycle"
        )

    finally:

        worker.close()

    print("\nEXPERIMENT E: Legacy compatibility")

    with RecoverableProcessWorker(dummy_task) as worker:

        check(
            worker.state == "IDLE",
            "Context manager remains compatible"
        )

    check(
        worker.state == "CLOSED",
        "Context manager confirms cleanup"
    )

    check(
        worker.close() is True,
        "Legacy close without timeout remains supported"
    )

    print("\nEXPERIMENT F: Resource verification")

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

    print(
        f"\nBOUNDED OPTIMIZER CHECKS PASSED: "
        f"{len(checks)}/{len(checks)}"
    )


if __name__ == "__main__":

    mp.freeze_support()

    main()
