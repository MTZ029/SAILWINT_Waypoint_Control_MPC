import multiprocessing as mp
import threading
import shutil

from pathlib import Path
from time import monotonic, sleep
from unittest.mock import patch

from advanced_qgc_preparation_process import (
    PreparationProcess
)


checks = []


def check(condition, description):

    if not condition:
        raise AssertionError(description)

    checks.append(description)

    print("PASS |", description)


def dummy_prepare(config):

    return {"value": config}


def rejects(action):

    try:
        action()
    except RuntimeError:
        return True

    return False


def wait_until(predicate, timeout=15.):

    deadline = monotonic() + timeout

    while monotonic() < deadline:

        if predicate():
            return

        sleep(.01)

    raise TimeoutError("Condition not reached")


def filesystem_failure():

    return patch(
        "advanced_qgc_preparation_process.shutil.rmtree",
        side_effect=PermissionError(
            "Injected temporary directory lock"
        )
    )


def main():

    initial_children = {
        child.pid
        for child in mp.active_children()
    }

    initial_threads = {
        thread.ident
        for thread in threading.enumerate()
    }

    directories = set()

    print("\nEXPERIMENT A: Collection cleanup failure")

    manager = PreparationProcess(
        prepare=dummy_prepare
    )

    try:

        manager.submit(123)

        directory = Path(manager._directory)

        directories.add(directory)

        wait_until(lambda: not manager.alive)

        check(
            manager.pending,
            "Completed preparation remains owned"
        )

        with filesystem_failure():

            check(
                manager.collect() is None,
                "No result published before cleanup"
            )

            check(
                manager._process is None,
                "Finished process handle released"
            )

            check(
                manager.pending,
                "Unfinished directory remains pending"
            )

            check(
                Path(manager._directory) == directory,
                "Original directory ownership retained"
            )

            check(
                directory.exists(),
                "Injected filesystem failure reproduced"
            )

            check(
                rejects(lambda: manager.submit(456)),
                "New preparation blocked"
            )

            check(
                manager.collect() is None,
                "Repeated failed cleanup remains pending"
            )

            check(
                Path(manager._directory) == directory,
                "Directory reference not overwritten"
            )

        result = manager.collect()

        check(
            result is not None
            and result[0] is False,
            "Obsolete result explicitly discarded"
        )

        check(
            not directory.exists(),
            "Original directory removed on retry"
        )

        check(
            not manager.pending,
            "Pending cleared after confirmed cleanup"
        )

        check(
            manager._directory is None,
            "Directory ownership released"
        )

        check(
            manager.collect() is None,
            "Discard result consumed exactly once"
        )

        manager.submit(456)

        fresh_directory = Path(manager._directory)

        directories.add(fresh_directory)

        wait_until(lambda: not manager.alive)

        check(
            manager.collect() == (
                True,
                {"value": 456}
            ),
            "Fresh preparation succeeds"
        )

        check(
            not fresh_directory.exists(),
            "Fresh directory removed"
        )

        check(
            not manager.pending,
            "Fresh preparation fully released"
        )

    finally:

        manager.close(timeout=5.)


    print("\nEXPERIMENT B: Cancellation cleanup failure")

    manager = PreparationProcess(
        prepare=dummy_prepare
    )

    try:

        manager.submit(789)

        directory = Path(manager._directory)

        directories.add(directory)

        wait_until(lambda: not manager.alive)

        with filesystem_failure():

            check(
                manager.cancel(timeout=1.) is False,
                "Incomplete cancellation reported"
            )

            check(
                manager.pending,
                "Cancellation retains pending ownership"
            )

            check(
                manager._process is None,
                "Cancelled process handle released"
            )

            check(
                Path(manager._directory) == directory,
                "Cancellation retains directory"
            )

            check(
                rejects(lambda: manager.submit(999)),
                "Submission blocked during cleanup"
            )

        check(
            manager.cancel(timeout=1.) is True,
            "Cancellation retry succeeds"
        )

        check(
            not directory.exists(),
            "Cancelled directory removed"
        )

        check(
            not manager.pending,
            "Cancellation ownership released"
        )

        check(
            manager.collect() is None,
            "Cancelled result cannot reappear"
        )

    finally:

        manager.close(timeout=5.)


    print("\nEXPERIMENT C: Permanent shutdown failure")

    manager = PreparationProcess(
        prepare=dummy_prepare
    )

    try:

        manager.submit(321)

        directory = Path(manager._directory)

        directories.add(directory)

        wait_until(lambda: not manager.alive)

        with filesystem_failure():

            check(
                manager.close(timeout=1.) is False,
                "Incomplete shutdown reported"
            )

            check(
                manager.pending,
                "Shutdown retains pending resources"
            )

            check(
                manager._closed,
                "Permanent shutdown prevents new work"
            )

            check(
                Path(manager._directory) == directory,
                "Shutdown retains directory ownership"
            )

            check(
                rejects(lambda: manager.submit(654)),
                "New work rejected during shutdown"
            )

            check(
                manager.close(timeout=1.) is False,
                "Repeated incomplete shutdown reported"
            )

        check(
            manager.close(timeout=1.) is True,
            "Explicit shutdown retry succeeds"
        )

        check(
            not directory.exists(),
            "Shutdown directory removed"
        )

        check(
            not manager.pending,
            "All preparation resources released"
        )

        check(
            manager.close(timeout=0.) is True,
            "Repeated close idempotent"
        )

        check(
            rejects(lambda: manager.submit(654)),
            "Closed manager cannot be reused"
        )

    finally:

        manager.close(timeout=5.)


    print("\nEXPERIMENT D: Invalid timeout protection")

    manager = PreparationProcess(
        prepare=dummy_prepare
    )

    try:

        for method in (
            manager.close,
            manager.cancel
        ):

            for value in (
                -1.,
                float("nan"),
                float("inf"),
                True,
                "invalid"
            ):

                rejected = False

                try:
                    method(timeout=value)
                except (ValueError, TypeError):
                    rejected = True

                check(
                    rejected,
                    f"{method.__name__} rejects {value!r}"
                )

        check(
            not manager._closed,
            "Invalid timeout does not close manager"
        )

        check(
            not manager._discard,
            "Invalid timeout does not discard work"
        )

        check(
            not manager.pending,
            "Invalid timeout creates no resources"
        )

        manager.submit(111)

        directory = Path(manager._directory)

        directories.add(directory)

        wait_until(lambda: not manager.alive)

        check(
            manager.collect() == (
                True,
                {"value": 111}
            ),
            "Manager remains usable"
        )

        check(
            not directory.exists(),
            "Valid preparation directory removed"
        )

    finally:

        manager.close(timeout=5.)


    print("\nEXPERIMENT E: Already removed directory")

    manager = PreparationProcess(
        prepare=dummy_prepare
    )

    try:

        manager.submit(222)

        directory = Path(manager._directory)

        directories.add(directory)

        wait_until(lambda: not manager.alive)

        shutil.rmtree(directory)

        result = manager.collect()

        check(
            result is not None
            and result[0] is False,
            "Missing result explicitly reported"
        )

        check(
            not manager.pending,
            "Missing directory does not block cleanup"
        )

        check(
            manager._directory is None,
            "Missing directory ownership released"
        )

    finally:

        manager.close(timeout=5.)


    print("\nEXPERIMENT F: Final resource verification")

    final_children = {
        child.pid
        for child in mp.active_children()
    }

    final_threads = {
        thread.ident
        for thread in threading.enumerate()
    }

    check(
        not final_children - initial_children,
        "No additional multiprocessing children"
    )

    check(
        not final_threads - initial_threads,
        "No additional threads"
    )

    check(
        all(
            not directory.exists()
            for directory in directories
        ),
        "No orphaned temporary directories"
    )

    print(
        "\nPREPARATION CLEANUP CHECKS PASSED:",
        len(checks)
    )


if __name__ == "__main__":

    mp.freeze_support()

    main()
