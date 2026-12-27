import multiprocessing as mp
import os
import psutil

from threading import Event
from time import monotonic, sleep
from math import isclose

from advanced_qgc_adapter import AdvancedQGCAdapter
from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_replacement import MissionReplacementCoordinator
from advanced_qgc_mission_bridge import convert_upload
from advanced_qgc_mission import prepare_mission


def stalled_prepare(config):
    while True:
        sleep(0.1)


def failing_prepare(config):
    raise RuntimeError("Injected process preparation failure")


def replacement_prepare(config):
    # The obsolete mission stalls indefinitely.
    if config.initial_soc == 80.:
        while True:
            sleep(0.1)

    # The latest mission performs genuine preparation.
    return prepare_mission(config)


def make_upload(soc=80.):
    return convert_upload(
        [
            (54.18, 12.09),
            (54.18015, 12.09),
            (54.18055, 12.09015)
        ],
        vessel_position=(54.18, 12.09),
        initial_soc=soc,
        initial_speed_mps=1.,
        deadline_s=300.,
        wind_mode="MANUAL",
        wind_speed=7.,
        wind_direction=270.
    )


def wait_until(predicate, action=None, timeout=120.):
    deadline = monotonic() + timeout

    while monotonic() < deadline:
        if action is not None:
            action()

        if predicate():
            return

        sleep(.01)

    raise TimeoutError("Condition not reached")


def process_identity(pid):
    return pid, psutil.Process(pid).create_time()


def process_exists(identity):
    pid, created = identity

    try:
        process = psutil.Process(pid)

        return (
            process.create_time() == created
            and process.is_running()
        )

    except psutil.NoSuchProcess:
        return False


def rejected(function):
    try:
        function()

    except RuntimeError:
        return True

    return False


def main():
    count = 0

    def check(ok, label):
        nonlocal count

        assert ok, label

        count += 1
        print("PASS |", label)

    before = {
        child.pid
        for child in mp.active_children()
    }

    config = make_upload().config

    # ==========================================
    # EXPERIMENT A: Genuine process preparation
    # ==========================================

    print("\nEXPERIMENT A: Genuine process preparation")

    a = AdvancedQGCAdapter()

    try:
        check(a.preparation_mode == "PROCESS",
              "Production process mode selected")

        check(a.get_state()["status"] == "IDLE",
              "Initially IDLE")

        start = monotonic()

        a.prepare(config)

        pid = a._process.pid
        identity = process_identity(pid)
        directory = a._process._directory

        check(a.preparation_pending,
              "Preparation ownership established")

        check(a.get_state()["status"] == "PREPARING",
              "PREPARING published")

        check(pid != os.getpid(),
              "Separate child process")

        check(
            rejected(lambda: a.prepare(config)),
            "Overlapping preparation rejected"
        )

        check(rejected(a.start),
              "Premature START rejected")

        check(rejected(a.retire),
              "Premature retirement rejected")

        wait_until(
            lambda: a.get_state()["status"]
            in ("READY", "FAILED"),
            action=a.poll
        )

        print("PREPARATION TIME:", monotonic() - start)

        check(a.get_state()["status"] == "READY",
              "Genuine mission READY")

        check(not a.preparation_pending,
              "Preparation ownership released")

        check(not process_exists(identity),
              "Preparation child exited")

        check(not directory.exists(),
              "Preparation files removed")

        check(
            isclose(
                a._prepared.predicted_net_energy_wh,
                -1.3472136116029105,
                abs_tol=1e-8,
                rel_tol=1e-8
            ),
            "Validated energy prediction preserved"
        )

        check(len(a._prepared.legs) == 2,
              "Optimized route preserved")

        check(a.abort() is True,
              "Ready mission aborted")

        check(a.get_state()["status"] == "ABORTED",
              "ABORTED published")

        check(a._prepared is None,
              "Prepared mission discarded")

        check(a.retire() is True,
              "Retirement succeeds")

        check(a.get_state()["status"] == "IDLE",
              "IDLE restored")

        check(a.close() is True,
              "Adapter closes")

    finally:
        if not a.close():
            raise RuntimeError("Experiment A cleanup failed")

    # ==========================================
    # EXPERIMENT B: Abort stalled preparation
    # ==========================================

    print("\nEXPERIMENT B: Abort stalled preparation")

    a = AdvancedQGCAdapter(
        prepare=stalled_prepare,
        preparation_mode="PROCESS"
    )

    try:
        a.prepare(config)

        pid = a._process.pid
        identity = process_identity(pid)
        directory = a._process._directory

        sleep(.5)

        check(a._process.alive,
              "Stalled child alive")

        check(a.preparation_pending,
              "Stalled preparation pending")

        check(a.get_state()["status"] == "PREPARING",
              "PREPARING maintained")

        start = monotonic()

        check(a.abort() is True,
              "ABORT accepted")

        check(a.get_state()["status"] == "ABORTED",
              "ABORTED immediately published")

        wait_until(
            lambda: not a.preparation_pending,
            action=a.poll,
            timeout=5.
        )

        elapsed = monotonic() - start

        print("ABORTED CHILD PID:", pid)
        print("ABORT CLEANUP TIME:", elapsed)

        check(elapsed < 2.,
              "Abort cleanup within observation budget")

        check(not process_exists(identity),
              "Stalled process actually terminated")

        check(not directory.exists(),
              "Stalled preparation files removed")

        check(a._prepared is None,
              "No obsolete prepared mission")

        for _ in range(10):
            a.poll()

        check(a.get_state()["status"] == "ABORTED",
              "Late result cannot restore READY")

        check(rejected(a.start),
              "Aborted mission cannot start")

        check(a.retire() is True,
              "Retirement permitted after cleanup")

        check(a.get_state()["status"] == "IDLE",
              "IDLE restored")

        check(a.close() is True,
              "Adapter closed")

    finally:
        if not a.close():
            raise RuntimeError("Experiment B cleanup failed")

    # ==========================================
    # EXPERIMENT C: Close stalled preparation
    # ==========================================

    print("\nEXPERIMENT C: Close stalled preparation")

    a = AdvancedQGCAdapter(
        prepare=stalled_prepare,
        preparation_mode="PROCESS"
    )

    try:
        a.prepare(config)

        pid = a._process.pid
        identity = process_identity(pid)
        directory = a._process._directory

        sleep(.5)

        check(a._process.alive,
              "Preparation child alive before shutdown")

        check(a.preparation_pending,
              "Preparation pending before shutdown")

        start = monotonic()

        result = a.close(timeout=1.)

        elapsed = monotonic() - start

        print("CLOSED CHILD PID:", pid)
        print("ADAPTER CLOSE TIME:", elapsed)

        check(result is True,
              "Shutdown confirmed")

        check(elapsed < 2.,
              "Shutdown within observation budget")

        check(a.get_state()["status"] == "CLOSED",
              "CLOSED published")

        check(not process_exists(identity),
              "Preparation process terminated")

        check(not directory.exists(),
              "Preparation directory removed")

        check(not a.preparation_pending,
              "No preparation ownership remaining")

        check(rejected(lambda: a.prepare(config)),
              "Closed adapter rejects preparation")

        check(rejected(a.start),
              "Closed adapter rejects START")

        check(rejected(a.abort),
              "Closed adapter rejects ABORT")

        check(a.close() is True,
              "Repeated shutdown idempotent")

    finally:
        if not a.close():
            raise RuntimeError("Experiment C cleanup failed")

    # ==========================================
    # EXPERIMENT D: Latest upload wins
    # ==========================================

    print("\nEXPERIMENT D: Process mission replacement")

    adapters = []

    def factory():
        adapter = AdvancedQGCAdapter(
            prepare=replacement_prepare,
            preparation_mode="PROCESS"
        )

        adapters.append(adapter)

        return adapter

    d = AdvancedQGCDispatcher(factory=factory)
    c = MissionReplacementCoordinator(d)

    try:
        c.replace(make_upload(80.))

        wait_until(
            lambda: (
                c.get_state()["status"] == "PREPARING"
                and c.get_state()["preparation_pending"]
                and d.pending_operation == "poll"
            ),
            action=c.tick,
            timeout=10.
        )

        first_generation = c.generation

        old = adapters[0]._process
        old_pid = old.pid
        old_identity = process_identity(old_pid)
        old_directory = old._directory

        check(old.alive,
              "Obsolete mission process alive")

        check(old.pending,
              "Obsolete mission preparation pending")

        check(not c.ready,
              "Obsolete mission not eligible")

        check(first_generation == 1,
              "Initial mission generation correct")

        c.replace(make_upload(70.))

        check(
            c.generation == first_generation + 1,
            "Replacement generation incremented"
        )

        check(not c.ready,
              "Replacement not prematurely READY")

        start = monotonic()

        wait_until(
            lambda: c.ready or c.status == "ERROR",
            action=c.tick
        )

        print("REPLACEMENT TIME:", monotonic() - start)

        check(c.status != "ERROR",
              "No coordinator error")

        check(c.ready,
              "Latest mission READY")

        check(not process_exists(old_identity),
              "Obsolete preparation process terminated")

        check(not old_directory.exists(),
              "Obsolete result directory removed")

        check(c.generation == 2,
              "Latest generation preserved")

        check(c.backend_generation == 2,
              "Backend generation matches latest upload")

        check(c.upload.config.initial_soc == 70.,
              "Latest upload retained")

        prepared = adapters[0]._prepared

        check(prepared.config.initial_soc == 70.,
              "Latest mission actually prepared")

        check(not adapters[0].preparation_pending,
              "No pending preparation")

        check(len(prepared.legs) >= 2,
              "Latest mission optimized route available")

        check(c.collect_command_result() is None,
              "No unsolicited command acknowledgement")

        c.close()

        wait_until(
            lambda: c.status == "CLOSED",
            action=c.tick
        )

        check(c.status == "CLOSED",
              "Coordinator closed")

        check(not d.busy,
              "Dispatcher released")

        check(c.upload is None,
              "Upload ownership released")

        check(c.backend_generation is None,
              "Backend identity released")

    finally:
        if c.status != "CLOSED":
            c.close()

            wait_until(
                lambda: c.status == "CLOSED",
                action=c.tick
            )

    # ==========================================
    # EXPERIMENT E: Preparation failure
    # ==========================================

    print("\nEXPERIMENT E: Process preparation failure")

    a = AdvancedQGCAdapter(
        prepare=failing_prepare,
        preparation_mode="PROCESS"
    )

    try:
        a.prepare(config)

        directory = a._process._directory

        wait_until(
            lambda: a.get_state()["status"] == "FAILED",
            action=a.poll
        )

        state = a.get_state()

        print("FAILURE STATE:", state)

        check(state["status"] == "FAILED",
              "Preparation failure published")

        check(
            "Injected process preparation failure"
            in state["reason"],
            "Failure reason preserved"
        )

        check(not a.preparation_pending,
              "Failed preparation ownership released")

        check(not directory.exists(),
              "Failure directory removed")

        check(a._prepared is None,
              "No invalid prepared mission")

        check(rejected(a.start),
              "Failed preparation cannot start")

        check(a.retire() is True,
              "Failed mission retired")

        check(a.close() is True,
              "Failed adapter closed")

    finally:
        if not a.close():
            raise RuntimeError("Experiment E cleanup failed")

    # ==========================================
    # EXPERIMENT F: Thread compatibility
    # ==========================================

    print("\nEXPERIMENT F: Incomplete thread shutdown")

    entered = Event()
    release = Event()

    def gated_prepare(config):
        entered.set()

        if not release.wait(10.):
            raise TimeoutError("Test gate expired")

        return object()

    a = AdvancedQGCAdapter(
        prepare=gated_prepare
    )

    try:
        check(a.preparation_mode == "THREAD",
              "Injected function uses THREAD mode")

        a.prepare(config)

        check(entered.wait(2.),
              "Preparation thread entered")

        start = monotonic()

        result = a.close(timeout=.25)

        elapsed = monotonic() - start

        print("INCOMPLETE CLOSE TIME:", elapsed)

        check(result is False,
              "Incomplete shutdown explicitly reported")

        check(elapsed < 1.,
              "Shutdown attempt returns without waiting")

        check(a.get_state()["status"] == "CLOSING",
              "No false CLOSED state")

        check(a.preparation_pending,
              "Unfinished job ownership retained")

        check(rejected(lambda: a.prepare(config)),
              "New preparation blocked during shutdown")

        check(rejected(a.start),
              "START blocked during shutdown")

        check(rejected(a.abort),
              "ABORT blocked during shutdown")

        check(rejected(a.retire),
              "Retirement blocked during shutdown")

        release.set()

        wait_until(
            lambda: a._job.done(),
            timeout=5.
        )

        check(a.close(timeout=1.) is True,
              "Explicit shutdown retry succeeds")

        check(a.get_state()["status"] == "CLOSED",
              "CLOSED after confirmed cleanup")

        check(not a.preparation_pending,
              "Preparation ownership released")

        check(a._prepared is None,
              "Late preparation discarded")

        check(a.close() is True,
              "Repeated close succeeds")

    finally:
        release.set()

        wait_until(
            lambda: a.close(timeout=1.),
            timeout=5.
        )

    # ==========================================
    # EXPERIMENT G: Final resource verification
    # ==========================================

    print("\nEXPERIMENT G: Final resource verification")

    after = {
        child.pid
        for child in mp.active_children()
    }

    print("INITIAL CHILDREN:", before)
    print("FINAL CHILDREN:", after)

    check(
        not (after - before),
        "No additional active multiprocessing children"
    )

    assert count == 91, count

    print("\nINTEGRATED PROCESS CHECKS PASSED: 91/91")


if __name__ == "__main__":
    mp.freeze_support()
    main()
