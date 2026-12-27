
"""Independent background navigation thread validation.

Simulation only.
Uses controlled optimization rejection responses.
"""

import math
import time
import threading

from copy import deepcopy
from dataclasses import replace

from advanced_vessel_worker import AdvancedVesselWorker
from async_optimization_worker import WindSnapshot
from coupled_vessel_model_advanced import CoupledVessel
from steady_state_optimizer_advanced import optimize_trim
from future_state_predictor import Leg


results = []


def check(name, condition):

    results.append(bool(condition))

    print(
        f"{'PASS' if condition else 'FAIL'} | {name}",
        flush=True
    )


class ControlledWorker:

    def __init__(self):

        self.job = None
        self.submissions = 0
        self.owner_threads = set()
        self.submitted_at = None

    def submit(self, job):

        self.owner_threads.add(
            threading.get_ident()
        )

        if self.job is not None:

            raise RuntimeError("Overlapping request")

        self.job = deepcopy(job)
        self.submissions += 1

        self.submitted_at = time.monotonic()

    def poll(self):

        self.owner_threads.add(
            threading.get_ident()
        )

        if self.job is None:

            return None

        elapsed = (
            time.monotonic() - self.submitted_at
        )

        # Keep optimization pending for one
        # wall-clock second without blocking.
        if elapsed < 1.0:

            return None

        job = self.job
        self.job = None

        return dict(
            request_id=job.request_id,
            mission_version=job.mission_version,
            forecast_revision=job.forecast_revision,
            status="REJECT",
            reason="Controlled test rejection",
            latency_seconds=elapsed
        )


def wait_until(predicate, timeout=5.0):

    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:

        if predicate():

            return True

        time.sleep(0.01)

    return bool(predicate())


def fixture():

    wind = WindSnapshot(
        speed=7.0,
        direction=270.0
    )

    trim = optimize_trim(
        0.0,
        1.0,
        7.0,
        270.0,
        initial_soc=80.0
    )

    assert trim is not None

    vessel = CoupledVessel(
        replace(
            trim["state"],
            x=0.0,
            y=0.0
        ),
        initial_soc=80.0
    )

    legs = (
        Leg(
            (0.0, 0.0),
            (0.0, 15.0),
            1.0,
            True
        ),
        Leg(
            (0.0, 15.0),
            (10.0, 60.0),
            1.0,
            True
        )
    )

    return vessel, legs, wind


def physical(state):

    return (
        state["time_s"],
        state["vessel"],
        state["energy_wh"],
        state["battery"],
        state["reached_waypoints"]
    )


def run_tests():

    print("\n=== BACKGROUND NAVIGATION THREAD ===\n")

    vessel, legs, wind = fixture()

    optimizer = ControlledWorker()

    worker = AdvancedVesselWorker(
        optimizer,
        interval=30.0,
        latency=15.0,
        threshold_wh=0.05
    )

    try:

        check(
            "Navigation thread initialized",
            worker.wait_ready()
        )

        check(
            "Navigation thread alive",
            worker.is_alive
        )

        check(
            "Initial IDLE status",
            worker.get_state()["status"] == "IDLE"
        )

        started = worker.start_mission(
            vessel,
            legs,
            wind,
            300.0
        )

        started.result(timeout=5.0)

        check(
            "Mission started in background",
            worker.get_state()["status"] == "RUNNING"
        )

        check(
            "Production threshold preserved",
            worker.get_state()[
                "energy_threshold_wh"
            ] == 0.05
        )

        check(
            "Original mandatory waypoint count",
            worker.get_state()["waypoint_count"] == 2
        )

        check(
            "Optimization becomes pending",
            wait_until(
                lambda: worker.get_state()[
                    "optimization_pending"
                ]
            )
        )

        check(
            "Physics advances during optimization",
            wait_until(
                lambda: (
                    worker.get_state()["time_s"] >= 0.3
                    and worker.get_state()[
                        "optimization_pending"
                    ]
                )
            )
        )

        check(
            "Original vessel remains unchanged",
            vessel.time == 0.0
        )

        print("\n=== PAUSE AND RESULT DRAINING ===\n")

        pause_started = time.monotonic()

        paused = worker.pause().result(
            timeout=3.0
        )

        pause_latency = (
            time.monotonic() - pause_started
        )

        check("Pause command accepted", paused)

        before = worker.get_state()

        check(
            "Pause acknowledged in telemetry",
            before["status"] == "PAUSED"
        )

        time.sleep(1.3)

        after = worker.get_state()

        check(
            "Paused vessel position frozen",
            after["vessel"] == before["vessel"]
        )

        check(
            "Paused simulation clock frozen",
            after["time_s"] == before["time_s"]
        )

        check(
            "Paused battery accounting frozen",
            after["battery"] == before["battery"]
        )

        check(
            "Pending optimization drained",
            not after["optimization_pending"]
        )

        check(
            "No route activation during pause",
            after["route_activations"] == 0
        )

        check(
            "No overlapping requests",
            optimizer.submissions == 1
        )

        print("\n=== TELEMETRY ISOLATION ===\n")

        snapshot = worker.get_state()

        snapshot["vessel"]["x"] = 99999
        snapshot["battery"].clear()

        check(
            "External telemetry cannot mutate vessel",
            physical(worker.get_state())
            == physical(after)
        )

        diagnostics = worker.get_diagnostics()

        diagnostics["events"].clear()

        check(
            "Diagnostics independently copied",
            len(
                worker.get_diagnostics()["events"]
            ) > 0
        )

        print("\n=== FORECAST AND RESUME ===\n")

        revision = after["forecast_revision"]

        worker.update_wind(
            WindSnapshot(
                speed=7.0,
                direction=280.0
            )
        ).result(timeout=3.0)

        check(
            "Forecast revision updated while paused",
            worker.get_state()["forecast_revision"]
            == revision + 1
        )

        check(
            "Forecast update does not move paused vessel",
            physical(worker.get_state())
            == physical(after)
        )

        worker.update_wind(wind).result(
            timeout=3.0
        )

        check(
            "Resume accepted",
            worker.resume().result(timeout=3.0)
        )

        check(
            "Navigation continues after resume",
            wait_until(
                lambda: worker.get_state()["time_s"]
                >= before["time_s"] + 0.3
            )
        )

        check(
            "Resumed mission remains running",
            worker.get_state()["status"] == "RUNNING"
        )

        print("\n=== CONCURRENT TELEMETRY READERS ===\n")

        reader_errors = QueueForErrors()

        def reader():

            try:

                previous = -1.0

                for _ in range(100):

                    state = worker.get_state()

                    current = state["time_s"]

                    assert math.isfinite(current)
                    assert current >= previous
                    assert "energy_wh" in state
                    assert "vessel" in state

                    previous = current

                    time.sleep(0.002)

            except Exception as exc:

                reader_errors.add(repr(exc))

        readers = [
            threading.Thread(target=reader)
            for _ in range(3)
        ]

        for thread in readers:

            thread.start()

        for thread in readers:

            thread.join(timeout=3.0)

        check(
            "Concurrent telemetry readers complete",
            all(
                not thread.is_alive()
                for thread in readers
            )
        )

        check(
            "No concurrent telemetry errors",
            not reader_errors.get()
        )

        print("\n=== ABORT PROTECTION ===\n")

        abort_started = time.monotonic()

        check(
            "Abort accepted",
            worker.abort().result(timeout=3.0)
        )

        abort_latency = (
            time.monotonic() - abort_started
        )

        aborted = worker.get_state()

        time.sleep(1.3)

        final = worker.get_state()

        check(
            "Aborted mission status preserved",
            final["status"] == "ABORTED"
        )

        check(
            "Aborted physical state frozen",
            physical(final) == physical(aborted)
        )

        check(
            "No route activation after abort",
            final["route_activations"] == 0
        )

        check(
            "Outstanding optimization drained",
            not final["optimization_pending"]
        )

        check(
            "Aborted mission cannot resume",
            not worker.resume().result(timeout=3.0)
        )

        check(
            "Optimization accessed by one owner thread",
            len(optimizer.owner_threads) == 1
        )

        check(
            "Optimization not owned by main thread",
            threading.get_ident()
            not in optimizer.owner_threads
        )

        metrics = final["navigation_metrics"]

        check(
            "Navigation ticks recorded",
            metrics["ticks"] > 0
        )

        check(
            "Running physics ticks recorded",
            metrics["running_ticks"] > 0
        )

        print("\nTiming summary:")

        print(
            "Pause acknowledgement [ms]:",
            pause_latency * 1000
        )

        print(
            "Abort acknowledgement [ms]:",
            abort_latency * 1000
        )

        print(
            "Maximum tick computation [ms]:",
            metrics["maximum_tick_seconds"] * 1000
        )

        print(
            "Maximum scheduling lateness [ms]:",
            metrics[
                "maximum_lateness_seconds"
            ] * 1000
        )

        print(
            "Computation overruns:",
            metrics["overruns"]
        )

        print(
            "Simulation time [s]:",
            final["time_s"]
        )

    finally:

        closed = worker.close(timeout=5.0)

    print("\n=== THREAD SHUTDOWN ===\n")

    check(
        "Worker shutdown completed",
        closed
    )

    check(
        "Navigation thread terminated",
        not worker.is_alive
    )

    check(
        "Closed status published",
        worker.get_state()["status"] == "CLOSED"
    )

    try:

        worker.resume().result(timeout=1.0)
        rejected = False

    except RuntimeError:

        rejected = True

    check(
        "Commands rejected after shutdown",
        rejected
    )

    check(
        "Repeated shutdown safe",
        worker.close()
    )

    print("\n" + "=" * 60)

    print(
        f"CHECKS PASSED: "
        f"{sum(results)} / {len(results)}"
    )

    print("=" * 60)

    if not all(results):

        raise SystemExit(1)


class QueueForErrors:

    def __init__(self):

        self._lock = threading.Lock()
        self._errors = []

    def add(self, error):

        with self._lock:

            self._errors.append(error)

    def get(self):

        with self._lock:

            return tuple(self._errors)


if __name__ == "__main__":

    run_tests()
