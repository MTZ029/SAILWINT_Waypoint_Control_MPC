
"""SAILWINT simulation-only asynchronous vessel worker.

One thread owns the incremental controller.
Commands are FIFO and applied between controller calls.
Simulation time freezes while planning.
Telemetry reads never acquire a lock held by the optimizer.

Optional engineering recording preserves the executed mission
for automatic post-mission performance analysis.
"""

import math
import queue
import threading
import time

from mission_data_logger import MissionDataLogger


# ============================================================
# 1. ASYNCHRONOUS VESSEL WORKER
# ============================================================

class VesselWorker:

    def __init__(
        self,
        controller,
        simulation_rate=10.0,
        dt=0.1,
        record_mission=False,
        sample_interval=1.0
    ):

        if not all(
            math.isfinite(v) and v > 0
            for v in (simulation_rate, dt)
        ):
            raise ValueError(
                "Invalid simulation rate or timestep"
            )

        # Ownership is transferred to the worker.
        # Do not call the controller externally.
        self._controller = controller

        self._period = dt / simulation_rate

        self._commands = queue.Queue()

        self._lock = threading.Lock()

        self._snapshot = dict(
            controller.get_state(),
            busy=False
        )

        self._stop = threading.Event()

        # Optional engineering mission recording.
        self._mission_logger = (
            MissionDataLogger(
                sample_interval=sample_interval
            )
            if record_mission
            else None
        )

        self._completed_mission = None

        self._recording_error = None

        # All attributes must be initialized before
        # starting the background thread.
        self._thread = threading.Thread(
            target=self._run,
            daemon=True
        )

        self._thread.start()

    # ========================================================
    # 2. COMMAND INTERFACE
    # ========================================================

    def command(self, name):

        if name not in (
            "start_mission",
            "pause",
            "resume",
            "abort",
            "replan"
        ):
            raise ValueError("Unknown command")

        if (
            self._stop.is_set()
            or not self._thread.is_alive()
        ):
            raise RuntimeError("Worker closed")

        self._commands.put(name)

    # ========================================================
    # 3. THREAD-SAFE TELEMETRY
    # ========================================================

    def get_state(self):

        with self._lock:

            return dict(self._snapshot)

    # ========================================================
    # 4. ENGINEERING MISSION RECORDING
    # ========================================================

    def _record_engineering_state(self, state):

        if (
            self._mission_logger is None
            or self._completed_mission is not None
            or self._recording_error is not None
        ):
            return

        # Recording starts after start_mission().
        if state["status"] == "IDLE":
            return

        try:

            wind = self._controller.planner.wind(
                *state["position"],
                state["time_s"]
            )

            terminal = state["status"] in (
                "SUCCESS",
                "FAILED",
                "ABORTED"
            )

            self._mission_logger.record(
                state,
                wind,
                force=terminal
            )

            if not terminal:
                return

            config = self._controller.config

            summary = self._mission_logger.summary(
                auxiliary_power=config.auxiliary_power
            )

            summary["deadline_s"] = config.deadline

            summary["deadline_margin_s"] = (
                config.deadline
                - summary["duration_s"]
            )

            summary["reason"] = state["reason"]

            summary["method"] = "MPC"

            summary["reference_speed_mps"] = None

            completed = {
                "summary": summary,
                "logger": self._mission_logger,
                "final_state": dict(state)
            }

            # Completed history will no longer be
            # modified by the worker.
            with self._lock:

                self._completed_mission = completed

        except Exception as exc:

            # Recording failures must not interrupt
            # the navigation controller.
            with self._lock:

                self._recording_error = str(exc)

            print(
                "MISSION RECORDING ERROR:",
                exc
            )

    # ========================================================
    # 5. STATE PUBLICATION
    # ========================================================

    def _publish(self, busy=False):

        state = dict(
            self._controller.get_state(),
            busy=busy
        )

        # Record completed controller operations only.
        if not busy:

            self._record_engineering_state(state)

        # Publish after recording so that a SUCCESS
        # snapshot is accompanied by completed history.
        with self._lock:

            self._snapshot = state

    def _call(self, name):

        self._publish(busy=True)

        getattr(self._controller, name)()

        self._publish()

    # ========================================================
    # 6. BACKGROUND EXECUTION LOOP
    # ========================================================

    def _run(self):

        try:

            while not self._stop.is_set():

                try:

                    name = self._commands.get_nowait()

                except queue.Empty:

                    name = None

                if name is not None:

                    self._call(name)

                    continue

                if (
                    self._controller.get_state()["status"]
                    == "RUNNING"
                ):

                    start = time.monotonic()

                    self._call("step")

                    elapsed = time.monotonic() - start

                    self._stop.wait(
                        max(
                            0.0,
                            self._period - elapsed
                        )
                    )

                else:

                    self._stop.wait(0.01)

        except Exception as exc:

            with self._lock:

                self._snapshot = dict(
                    self._snapshot,
                    status="FAILED",
                    reason=str(exc),
                    busy=False
                )

        finally:

            self._stop.set()

    # ========================================================
    # 7. COMPLETED MISSION ACCESS
    # ========================================================

    def get_completed_mission(self):

        with self._lock:

            return self._completed_mission

    def get_recording_error(self):

        with self._lock:

            return self._recording_error

    # ========================================================
    # 8. WORKER SHUTDOWN
    # ========================================================

    def close(self, timeout=0.2):

        self._stop.set()

        self._thread.join(timeout)

        return not self._thread.is_alive()


# ============================================================
# 9. ORIGINAL WORKER VALIDATION UTILITIES
# ============================================================

def wait_for(worker, predicate, timeout=5):

    end = time.monotonic() + timeout

    while time.monotonic() < end:

        state = worker.get_state()

        if predicate(state):

            return state

        time.sleep(0.005)

    raise AssertionError(worker.get_state())


# ============================================================
# 10. ORIGINAL ASYNCHRONOUS WORKER TESTS
# ============================================================

def run_tests():

    # Deterministic fake controller isolates communication
    # from numerical physics.

    entered = threading.Event()

    release = threading.Event()

    class Fake:

        def __init__(self):

            self.status = "IDLE"

            self.t = 0

        def get_state(self):

            return dict(
                status=self.status,
                time_s=self.t
            )

        def start_mission(self):

            entered.set()

            if not release.wait(5):

                raise RuntimeError("Test timeout")

            self.status = "RUNNING"

        def step(self):

            self.t += 0.1

        def pause(self):

            self.status = "PAUSED"

        def resume(self):

            self.status = "RUNNING"

        def abort(self):

            self.status = "ABORTED"

    worker = VesselWorker(Fake())

    try:

        worker.command("start_mission")

        assert entered.wait(2)

        assert (
            worker.get_state()["busy"]
            and worker.get_state()["time_s"] == 0
        )

        print(
            "Telemetry accessible during blocked "
            "planning: PASSED"
        )

        worker.command("pause")

        release.set()

        before = wait_for(
            worker,
            lambda s:
                s["status"] == "PAUSED"
                and not s["busy"]
        )

        time.sleep(0.05)

        assert worker.get_state() == before

        print(
            "Queued pause and frozen state: PASSED"
        )

        worker.command("resume")

        wait_for(
            worker,
            lambda s: s["time_s"] > 0
        )

        print(
            "Resume and incremental execution: PASSED"
        )

        worker.command("abort")

        wait_for(
            worker,
            lambda s:
                s["status"] == "ABORTED"
                and not s["busy"]
        )

        print("Abort: PASSED")

    finally:

        release.set()

        assert worker.close(2)

    print("Worker shutdown: PASSED")

    print("ALL WORKER TESTS PASSED")


if __name__ == "__main__":

    run_tests()
