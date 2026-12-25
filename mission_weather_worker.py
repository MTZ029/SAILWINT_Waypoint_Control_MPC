"""SAILWINT asynchronous mission weather acquisition.

Simulation only.
"""

import threading
import time

from mission_weather_manager import prepare_mission_weather


class MissionWeatherWorker:

    def __init__(
        self,
        preparer=prepare_mission_weather
    ):

        if not callable(preparer):
            raise ValueError("Invalid weather preparer")

        self._preparer = preparer
        self._lock = threading.Lock()
        self._thread = None

        self._status = "IDLE"
        self._result = None
        self._error = None
        self._generation = 0
        self._closed = False

    # ========================================================
    # 1. SUBMIT WEATHER ACQUISITION
    # ========================================================

    def submit(self, config, **kwargs):

        with self._lock:

            if self._closed:
                raise RuntimeError("Weather worker closed")

            if (
                self._thread is not None
                and self._thread.is_alive()
            ):
                raise RuntimeError(
                    "Weather acquisition already active"
                )

            self._generation += 1
            generation = self._generation

            self._status = "FETCHING"
            self._result = None
            self._error = None

            self._thread = threading.Thread(
                target=self._run,
                args=(generation, config, kwargs),
                daemon=True,
                name="SAILWINT-WeatherWorker"
            )

            self._thread.start()

            return generation

    # ========================================================
    # 2. BACKGROUND ACQUISITION
    # ========================================================

    def _run(self, generation, config, kwargs):

        try:

            result = self._preparer(
                config=config,
                **kwargs
            )

        except Exception as exc:

            with self._lock:

                if (
                    generation == self._generation
                    and not self._closed
                ):

                    self._status = "FAILED"

                    self._error = (
                        f"{type(exc).__name__}: {exc}"
                    )

            return

        with self._lock:

            if (
                generation != self._generation
                or self._closed
            ):
                return

            self._result = result
            self._status = "READY"

    # ========================================================
    # 3. NONBLOCKING STATUS SNAPSHOT
    # ========================================================

    def snapshot(self):

        with self._lock:

            return {
                "status": self._status,
                "generation": self._generation,
                "error": self._error,
                "busy": (
                    self._thread is not None
                    and self._thread.is_alive()
                )
            }

    # ========================================================
    # 4. RETRIEVE COMPLETED WEATHER
    # ========================================================

    def get_result(self, generation=None):

        with self._lock:

            if (
                generation is not None
                and generation != self._generation
            ):
                return None

            if self._status != "READY":
                return None

            return self._result

    # ========================================================
    # 5. INVALIDATE AN OUTDATED REQUEST
    # ========================================================

    def invalidate(self):

        with self._lock:

            if self._closed:
                return

            self._generation += 1

            self._status = "IDLE"
            self._result = None
            self._error = None

    # ========================================================
    # 6. SHUTDOWN
    # ========================================================

    def shutdown(self, timeout=1.0):

        with self._lock:

            self._closed = True
            self._generation += 1

            self._status = "CLOSED"
            self._result = None
            self._error = None

            thread = self._thread

        if thread is not None:

            thread.join(timeout=timeout)

            return not thread.is_alive()

        return True


# ============================================================
# 7. TEST UTILITIES
# ============================================================

def wait_until_finished(worker, timeout=10.0):

    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:

        state = worker.snapshot()

        if not state["busy"]:
            return state

        time.sleep(0.01)

    raise TimeoutError(
        "Weather worker test timed out"
    )


# ============================================================
# 8. INDEPENDENT TESTS
# ============================================================

def run_tests():

    import os

    from unittest.mock import patch
    from mission_planner import MissionConfig

    print("SAILWINT BACKGROUND WEATHER WORKER")
    print("=" * 70)

    config = MissionConfig(
        goal=(600.0, 600.0),
        mandatory_waypoints=(
            (200.0, 0.0),
            (200.0, 400.0),
            (600.0, 600.0)
        )
    )

    options = {
        "origin_latitude": 54.18,
        "origin_longitude": 12.09
    }

    # --------------------------------------------------------
    # TEST 1: NONBLOCKING ACQUISITION
    # --------------------------------------------------------

    started = threading.Event()
    release = threading.Event()

    def delayed_preparer(config, **kwargs):

        started.set()

        if not release.wait(timeout=10.0):
            raise TimeoutError("Test release timed out")

        return {
            "mode": "TEST",
            "config": config
        }

    worker = MissionWeatherWorker(
        preparer=delayed_preparer
    )

    generation = worker.submit(config, **options)

    assert started.wait(timeout=2.0)

    assert worker.snapshot()["status"] == "FETCHING"

    assert worker.get_result() is None

    # Simulate the independent MAVLink communication loop.

    ticks = 0

    for _ in range(20):

        ticks += 1
        time.sleep(0.01)

    assert ticks == 20
    assert worker.snapshot()["busy"]

    print("Nonblocking weather acquisition: PASSED")
    print("Independent communication ticks:", ticks)

    # --------------------------------------------------------
    # TEST 2: DUPLICATE REQUEST REJECTION
    # --------------------------------------------------------

    try:

        worker.submit(config, **options)

    except RuntimeError:
        pass

    else:
        raise AssertionError(
            "Duplicate weather request accepted"
        )

    print("Duplicate request rejection: PASSED")

    # --------------------------------------------------------
    # TEST 3: COMPLETED WEATHER RETRIEVAL
    # --------------------------------------------------------

    release.set()

    state = wait_until_finished(worker)

    assert state["status"] == "READY"

    result = worker.get_result(generation)

    assert result is not None
    assert result["mode"] == "TEST"

    print("Completed weather retrieval: PASSED")

    assert worker.shutdown()

    # --------------------------------------------------------
    # TEST 4: INVALIDATED MISSION REQUEST
    # --------------------------------------------------------

    started.clear()
    release.clear()

    worker = MissionWeatherWorker(
        preparer=delayed_preparer
    )

    old_generation = worker.submit(
        config, **options
    )

    assert started.wait(timeout=2.0)

    worker.invalidate()

    release.set()

    wait_until_finished(worker)

    assert worker.snapshot()["status"] == "IDLE"

    assert worker.get_result(old_generation) is None

    print("Outdated mission result rejection: PASSED")

    assert worker.shutdown()

    # --------------------------------------------------------
    # TEST 5: API FAILURE HANDLING
    # --------------------------------------------------------

    def failed_preparer(config, **kwargs):

        raise ConnectionError(
            "Simulated weather API failure"
        )

    worker = MissionWeatherWorker(
        preparer=failed_preparer
    )

    worker.submit(config, **options)

    state = wait_until_finished(worker)

    assert state["status"] == "FAILED"
    assert state["error"] is not None
    assert worker.get_result() is None

    print("Weather API failure handling: PASSED")

    assert worker.shutdown()

    # --------------------------------------------------------
    # TEST 6: ACTUAL WEATHER MANAGER INTEGRATION
    # --------------------------------------------------------

    worker = MissionWeatherWorker()

    with patch.dict(os.environ, {
        "SAILWINT_WIND_MODE": "SIMULATED"
    }):

        generation = worker.submit(
            config, **options
        )

        state = wait_until_finished(worker)

        assert state["status"] == "READY"

        result = worker.get_result(generation)

        assert result["mode"] == "SIMULATED"

        wind = result["provider"](0, 0, 0)

        print(
            f"Weather: {wind['wind_speed_mps']:.3f} m/s"
            f" FROM {wind['wind_direction_deg']:.2f} deg"
        )

    print("Weather manager integration: PASSED")

    # --------------------------------------------------------
    # TEST 7: CLEAN SHUTDOWN
    # --------------------------------------------------------

    assert worker.shutdown()

    assert worker.snapshot()["status"] == "CLOSED"

    try:

        worker.submit(config, **options)

    except RuntimeError:
        pass

    else:
        raise AssertionError(
            "Closed worker accepted a request"
        )

    print("Worker shutdown: PASSED")

    print("\nALL BACKGROUND WEATHER WORKER TESTS PASSED")


if __name__ == "__main__":
    run_tests()
