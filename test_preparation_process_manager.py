import multiprocessing as mp
import os
import pickle
import psutil

from pathlib import Path
from math import isclose
from time import monotonic, sleep

from advanced_qgc_preparation_process import PreparationProcess
from advanced_qgc_mission import PreparedMission
from advanced_qgc_mission_bridge import convert_upload


def successful_prepare(config):
    return {
        "pid": os.getpid(),
        "soc": config.initial_soc,
        "origin": config.origin,
        "waypoints": config.waypoints
    }


def failing_prepare(config):
    raise RuntimeError("Injected preparation failure")


def stalled_prepare(config):
    marker = Path(config)

    marker.write_text(
        str(os.getpid()),
        encoding="utf-8"
    )

    while True:
        sleep(0.1)


def crashing_prepare(config):
    os._exit(23)


def unserializable_prepare(config):
    return lambda: None


def wait_until(predicate, timeout=10.0):
    deadline = monotonic() + timeout

    while monotonic() < deadline:
        if predicate():
            return

        sleep(0.01)

    raise TimeoutError("Condition not reached")


def collect(manager, timeout=120.0):
    deadline = monotonic() + timeout

    while monotonic() < deadline:
        result = manager.collect()

        if result is not None:
            return result

        sleep(0.01)

    raise TimeoutError("Preparation collection timed out")


def identity(pid):
    return psutil.Process(pid).create_time()


def process_exists(pid, created):
    try:
        process = psutil.Process(pid)

        return (
            process.create_time() == created
            and process.is_running()
        )

    except psutil.NoSuchProcess:
        return False


def rejected(function, exception=RuntimeError):
    try:
        function()

    except exception:
        return True

    return False


def main():
    count = 0

    def check(ok, label):
        nonlocal count

        assert ok, label

        count += 1
        print("PASS |", label)

    children_before = {
        child.pid
        for child in mp.active_children()
    }

    print("PARENT PID:", os.getpid())
    print("INITIAL CHILDREN:", children_before)

    upload = convert_upload(
        [
            (54.18, 12.09),
            (54.18015, 12.09),
            (54.18055, 12.09015)
        ],
        vessel_position=(54.18, 12.09),
        initial_soc=80.,
        initial_speed_mps=1.,
        deadline_s=300.,
        wind_mode="MANUAL",
        wind_speed=7.,
        wind_direction=270.
    )

    config = upload.config

    # ==========================================
    # EXPERIMENT A: Genuine mission preparation
    # ==========================================

    print("\nEXPERIMENT A: Genuine preparation")

    manager = PreparationProcess()

    try:
        check(not manager.pending,
              "Initially idle")

        check(manager.pid is None,
              "Initially no process identity")

        start = monotonic()

        manager.submit(config)

        pid = manager.pid
        created = identity(pid)
        directory = manager._directory

        check(manager.pending,
              "Genuine preparation pending")

        check(pid != os.getpid(),
              "Separate child process")

        check(directory.is_dir(),
              "Private result directory created")

        check(
            rejected(lambda: manager.submit(config)),
            "Overlapping preparation rejected"
        )

        result = collect(manager)

        print("GENUINE PREPARATION TIME:",
              monotonic() - start)

        check(result[0] is True,
              "Genuine preparation succeeded")

        prepared = result[1]

        check(
            isinstance(prepared, PreparedMission),
            "PreparedMission type preserved"
        )

        check(
            prepared.config.origin == config.origin,
            "Origin preserved"
        )

        check(
            prepared.config.waypoints == config.waypoints,
            "Waypoints preserved"
        )

        check(
            len(prepared.legs) == 2,
            "Two optimized navigation legs"
        )

        check(
            isclose(
                prepared.predicted_net_energy_wh,
                -1.3472136116029105,
                rel_tol=1e-8,
                abs_tol=1e-8
            ),
            "Validated reference energy preserved"
        )

        check(
            all(leg.mandatory for leg in prepared.legs),
            "Mandatory arrivals preserved"
        )

        check(
            not process_exists(pid, created),
            "Genuine child process exited"
        )

        check(not directory.exists(),
              "Genuine result directory removed")

        check(not manager.pending,
              "Preparation ownership released")

        check(manager.collect() is None,
              "Result consumed exactly once")

        check(manager.close() is True,
              "Manager closed")

    finally:
        if not manager.close():
            raise RuntimeError("Experiment A cleanup failed")

    # ==========================================
    # EXPERIMENT B: Preparation exception
    # ==========================================

    print("\nEXPERIMENT B: Preparation exception")

    manager = PreparationProcess(
        prepare=failing_prepare
    )

    try:
        manager.submit(config)

        directory = manager._directory

        result = collect(manager)

        print("FAILURE RESULT:", result)

        check(result[0] is False,
              "Preparation failure reported")

        check(
            "Injected preparation failure" in result[1],
            "Original failure reason preserved"
        )

        check(not manager.pending,
              "Failed preparation released")

        check(not directory.exists(),
              "Failure directory removed")

        check(manager.collect() is None,
              "Failure consumed once")

        check(manager.close() is True,
              "Failed manager closed")

    finally:
        if not manager.close():
            raise RuntimeError("Experiment B cleanup failed")

    # ==========================================
    # EXPERIMENT C: Permanent process stall
    # ==========================================

    print("\nEXPERIMENT C: Permanent child stall")

    import tempfile

    with tempfile.TemporaryDirectory(
        prefix="sailwint-stall-test-"
    ) as temporary:

        marker = Path(temporary) / "entered.txt"

        manager = PreparationProcess(
            prepare=stalled_prepare
        )

        try:
            manager.submit(str(marker))

            pid = manager.pid
            created = identity(pid)
            directory = manager._directory

            wait_until(marker.is_file)

            check(
                int(marker.read_text()) == pid,
                "Child entered permanent stall"
            )

            check(manager.alive,
                  "Stalled child genuinely alive")

            check(manager.pending,
                  "Stalled preparation pending")

            start = monotonic()

            iterations = 0

            while monotonic() - start < 0.5:
                assert manager.collect() is None
                iterations += 1
                sleep(0.005)

            print("RESPONSIVE POLL ITERATIONS:",
                  iterations)

            check(iterations > 10,
                  "Polling remains responsive")

            check(manager.alive,
                  "Child still stalled before cancellation")

            check(
                process_exists(pid, created),
                "Operating-system process confirmed"
            )

            start = monotonic()

            cancelled = manager.cancel(timeout=1.0)

            elapsed = monotonic() - start

            print("TERMINATED PID:", pid)
            print("CANCELLATION TIME:", elapsed)

            check(cancelled is True,
                  "Cancellation confirmed")

            check(elapsed < 2.0,
                  "Cancellation within observation budget")

            check(
                not process_exists(pid, created),
                "Stalled operating-system process exited"
            )

            check(not manager.alive,
                  "No live preparation process")

            check(not manager.pending,
                  "Stalled job ownership released")

            check(manager.pid is None,
                  "Process identity released")

            check(not directory.exists(),
                  "Stalled job directory removed")

            check(manager.collect() is None,
                  "Cancelled result cannot be published")

            check(manager.cancel() is True,
                  "Repeated cancellation is idempotent")

            check(manager.close() is True,
                  "Manager closes after termination")

        finally:
            if not manager.close():
                raise RuntimeError(
                    "Experiment C cleanup failed"
                )

    # ==========================================
    # EXPERIMENT D: Unexpected process exit
    # ==========================================

    print("\nEXPERIMENT D: Abrupt child exit")

    manager = PreparationProcess(
        prepare=crashing_prepare
    )

    try:
        manager.submit(config)

        directory = manager._directory

        result = collect(manager)

        print("CRASH RESULT:", result)

        check(result[0] is False,
              "Abrupt exit reported as failure")

        check("23" in result[1],
              "Child exit code preserved")

        check(not manager.pending,
              "Crashed process ownership released")

        check(not directory.exists(),
              "Crash directory removed")

        check(manager.collect() is None,
              "Crash result consumed once")

        check(manager.close() is True,
              "Manager closed after crash")

    finally:
        if not manager.close():
            raise RuntimeError("Experiment D cleanup failed")

    # ==========================================
    # EXPERIMENT E: Obsolete completed result
    # ==========================================

    print("\nEXPERIMENT E: Obsolete completed result")

    manager = PreparationProcess(
        prepare=successful_prepare
    )

    try:
        manager.submit(config)

        directory = manager._directory

        wait_until(lambda: not manager.alive)

        check(manager.pending,
              "Completed result still uncollected")

        check(manager._destination.is_file(),
              "Completed result exists")

        check(manager.cancel() is True,
              "Completed obsolete result discarded")

        check(manager.collect() is None,
              "Obsolete result never published")

        check(not directory.exists(),
              "Obsolete result files removed")

        check(not manager.pending,
              "Obsolete job ownership released")

        manager.submit(config)

        result = collect(manager)

        check(result[0] is True,
              "Fresh preparation succeeds after discard")

        check(result[1]["soc"] == 80.,
              "Fresh result configuration correct")

        check(manager.close() is True,
              "Manager closed")

    finally:
        if not manager.close():
            raise RuntimeError("Experiment E cleanup failed")

    # ==========================================
    # EXPERIMENT F: Repeated preparation
    # ==========================================

    print("\nEXPERIMENT F: Repeated preparation")

    manager = PreparationProcess(
        prepare=successful_prepare
    )

    identities = set()

    try:
        for cycle in range(1, 4):

            print("CYCLE:", cycle)

            manager.submit(config)

            pid = manager.pid
            created = identity(pid)
            directory = manager._directory

            check(
                (pid, created) not in identities,
                "Fresh child identity"
            )

            identities.add((pid, created))

            result = collect(manager)

            check(result[0] is True,
                  "Preparation succeeded")

            check(result[1]["pid"] == pid,
                  "Correct result process identity")

            check(
                not process_exists(pid, created),
                "Child exited"
            )

            check(not directory.exists(),
                  "Temporary directory removed")

            check(not manager.pending,
                  "Manager reusable")

        check(len(identities) == 3,
              "Three independent process identities")

        check(manager.close() is True,
              "Repeated preparation manager closed")

    finally:
        if not manager.close():
            raise RuntimeError("Experiment F cleanup failed")

    # ==========================================
    # EXPERIMENT G: Input and close protection
    # ==========================================

    print("\nEXPERIMENT G: Input and shutdown protection")

    manager = PreparationProcess(
        prepare=successful_prepare
    )

    try:
        for value in (-1, float("nan"), float("inf")):

            check(
                rejected(
                    lambda v=value: manager.cancel(v),
                    ValueError
                ),
                f"Invalid cancellation timeout rejected: {value}"
            )

        check(
            rejected(
                lambda: manager.submit(lambda: None),
                (AttributeError, pickle.PicklingError, TypeError)
            ),
            "Unserializable input rejected"
        )

        check(not manager.pending,
              "Invalid input creates no job")

        check(manager.pid is None,
              "Invalid input creates no process")

        check(manager._directory is None,
              "Invalid input creates no directory")

        check(manager.close() is True,
              "Idle manager closes")

        check(
            rejected(lambda: manager.submit(config)),
            "Closed manager rejects preparation"
        )

        check(manager.close() is True,
              "Repeated close is idempotent")

    finally:
        if not manager.close():
            raise RuntimeError("Experiment G cleanup failed")

    # ==========================================
    # EXPERIMENT H: Unserializable child result
    # ==========================================

    print("\nEXPERIMENT H: Unserializable child result")

    manager = PreparationProcess(
        prepare=unserializable_prepare
    )

    try:
        manager.submit(config)

        directory = manager._directory

        result = collect(manager)

        print("SERIALIZATION FAILURE:", result)

        check(result[0] is False,
              "Unserializable result reported as failure")

        check(
            "pickle" in result[1].lower(),
            "Serialization failure reason preserved"
        )

        check(not manager.pending,
              "Serialization failure ownership released")

        check(not directory.exists(),
              "Serialization failure directory removed")

        check(manager.close() is True,
              "Manager closed after serialization failure")

    finally:
        if not manager.close():
            raise RuntimeError("Experiment H cleanup failed")

    # ==========================================
    # FINAL RESOURCE VERIFICATION
    # ==========================================

    children_after = {
        child.pid
        for child in mp.active_children()
    }

    print("\nINITIAL CHILDREN:", children_before)
    print("FINAL CHILDREN:", children_after)

    check(
        not (children_after - children_before),
        "No additional active multiprocessing children"
    )

    assert count == 91, count

    print("\nPROCESS MANAGER CHECKS PASSED: 91/91")


if __name__ == "__main__":
    mp.freeze_support()
    main()
