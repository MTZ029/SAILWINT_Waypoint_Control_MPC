
"""Navigation timing instrumentation validation.

Simulation only.
Artificial delays are confined to this test.
"""

import math
import time

from advanced_vessel_worker import AdvancedVesselWorker

from test_advanced_vessel_worker import (
    ControlledWorker,
    fixture,
    wait_until
)


results = []


def check(name, condition):

    results.append(bool(condition))

    print(
        f"{'PASS' if condition else 'FAIL'} | {name}",
        flush=True
    )


class DelayedNavigationWorker(AdvancedVesselWorker):

    def __init__(self, *args, **kwargs):

        self.injected_delay = False

        super().__init__(*args, **kwargs)

    def _prepare_snapshot(self):

        if (
            self._session.status == "RUNNING"
            and self._metrics["running_ticks"] >= 2
            and not self.injected_delay
        ):

            self.injected_delay = True

            # Deliberately exceed the 100 ms
            # computation budget once.
            time.sleep(0.15)

        return super()._prepare_snapshot()


def run_tests():

    print("\n=== TIMING INSTRUMENTATION ===\n")

    vessel, legs, wind = fixture()

    optimizer = ControlledWorker()

    worker = DelayedNavigationWorker(
        optimizer,
        interval=30.0,
        latency=15.0,
        threshold_wh=0.05
    )

    try:

        check(
            "Worker initialized",
            worker.wait_ready()
        )

        worker.start_mission(
            vessel,
            legs,
            wind,
            300.0
        ).result(timeout=5.0)

        check(
            "Mission started",
            worker.get_state()["status"] == "RUNNING"
        )

        detected = wait_until(
            lambda: (
                worker.get_state()
                .get("navigation_metrics", {})
                .get("overruns", 0) >= 1
            ),
            timeout=5.0
        )

        check(
            "Artificial computation overrun detected",
            detected
        )

        metrics = worker.get_state()[
            "navigation_metrics"
        ]

        required = (
            "ticks",
            "running_ticks",
            "overruns",
            "deadline_misses",
            "maximum_tick_seconds",
            "maximum_lateness_seconds",
            "maximum_response_seconds",
            "last_tick_seconds",
            "last_lateness_seconds",
            "last_response_seconds"
        )

        check(
            "All timing metrics available",
            all(key in metrics for key in required)
        )

        check(
            "Timing values finite and nonnegative",
            all(
                math.isfinite(metrics[key])
                and metrics[key] >= 0
                for key in required
            )
        )

        check(
            "Maximum computation captures delay",
            metrics["maximum_tick_seconds"] >= 0.15
        )

        check(
            "Deadline miss detected",
            metrics["deadline_misses"] >= 1
        )

        check(
            "Deadline misses include overruns",
            metrics["deadline_misses"]
            >= metrics["overruns"]
        )

        check(
            "Maximum response includes computation",
            metrics["maximum_response_seconds"]
            >= metrics["maximum_tick_seconds"]
        )

        check(
            "Maximum response includes lateness",
            metrics["maximum_response_seconds"]
            >= metrics["maximum_lateness_seconds"]
        )

        check(
            "Latest computation within recorded maximum",
            metrics["last_tick_seconds"]
            <= metrics["maximum_tick_seconds"]
        )

        check(
            "Latest response within recorded maximum",
            metrics["last_response_seconds"]
            <= metrics["maximum_response_seconds"]
        )

        check(
            "Response includes latest computation",
            metrics["last_response_seconds"]
            >= metrics["last_tick_seconds"]
        )

        check(
            "Response decomposition consistent",
            abs(
                metrics["last_response_seconds"]
                - metrics["last_tick_seconds"]
                - metrics["last_lateness_seconds"]
            ) < 0.005
        )

        check(
            "Running tick count valid",
            0 < metrics["running_ticks"]
            <= metrics["ticks"]
        )

        print("\n=== RECOVERY AFTER OVERRUN ===\n")

        previous_time = worker.get_state()["time_s"]

        check(
            "Navigation continues after overrun",
            wait_until(
                lambda: worker.get_state()["time_s"]
                >= previous_time + 0.3
            )
        )

        check(
            "Mission remains running",
            worker.get_state()["status"] == "RUNNING"
        )

        check(
            "Pause remains responsive",
            worker.pause().result(timeout=3.0)
        )

        paused = worker.get_state()

        time.sleep(0.3)

        check(
            "Simulation time frozen while paused",
            worker.get_state()["time_s"]
            == paused["time_s"]
        )

        check(
            "Abort remains available",
            worker.abort().result(timeout=3.0)
        )

        final = worker.get_state()[
            "navigation_metrics"
        ]

        check(
            "Maximum computation history preserved",
            final["maximum_tick_seconds"]
            >= metrics["maximum_tick_seconds"]
        )

        check(
            "Deadline miss history preserved",
            final["deadline_misses"]
            >= metrics["deadline_misses"]
        )

        print("\nTiming summary:")

        for key, value in final.items():

            if key.endswith("_seconds"):

                print(
                    f"{key}: {value * 1000:.6f} ms"
                )

            else:

                print(f"{key}: {value}")

    finally:

        closed = worker.close(timeout=5.0)

    check(
        "Worker shutdown successful",
        closed
    )

    check(
        "Navigation thread terminated",
        not worker.is_alive
    )

    print("\n" + "=" * 60)

    print(
        f"CHECKS PASSED: "
        f"{sum(results)} / {len(results)}"
    )

    print("=" * 60)

    if not all(results):

        raise SystemExit(1)


if __name__ == "__main__":

    run_tests()
