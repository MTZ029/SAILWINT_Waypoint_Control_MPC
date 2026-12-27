
"""Genuine multiprocessing integration test.

SAILWINT Chapter 17.8.2C.3B
Simulation only.

Integrates the background navigation thread
with the recoverable MPC optimization process.
"""

import math
import time
import multiprocessing

from advanced_vessel_worker import AdvancedVesselWorker

from recoverable_planning_pipeline import (
    RecoverablePlanningPipeline
)

from worker_timeout_policy import (
    WorkerTimeoutParameters
)

from test_advanced_vessel_worker import (
    fixture,
    physical,
    wait_until
)


results = []


def check(name, condition):

    passed = bool(condition)

    results.append(passed)

    print(
        f"{'PASS' if passed else 'FAIL'} | {name}",
        flush=True
    )


def require(name, condition):

    check(name, condition)

    if not condition:

        raise AssertionError(name)


def print_metrics(state):

    metrics = state["navigation_metrics"]

    print("\nNavigation timing summary:")

    for key, value in metrics.items():

        if key.endswith("_seconds"):

            print(
                f"{key}: {value * 1000:.6f} ms"
            )

        else:

            print(f"{key}: {value}")


def run_tests():

    print(
        "\n=== GENUINE MULTIPROCESSING INTEGRATION ===\n"
    )

    vessel, legs, wind = fixture()

    parameters = WorkerTimeoutParameters(
        hard_timeout_s=40.0,
        retry_delay_s=2.0,
        maximum_consecutive_recoveries=3
    )

    optimizer = RecoverablePlanningPipeline(
        parameters=parameters
    )

    worker = None
    final = None
    navigation_closed = False

    try:

        worker = AdvancedVesselWorker(
            optimizer,
            interval=30.0,
            latency=15.0,
            threshold_wh=0.05,
            adaptive_latency=True,
            speeds=(1.0,),
            detour_fraction=0.0,
            beam_width=3,
            samples=2,
            horizon=30.0,
            reserve=10.0
        )

        require(
            "Navigation thread initialized",
            worker.wait_ready(timeout=5.0)
        )

        require(
            "Initial IDLE status",
            worker.get_state()["status"] == "IDLE"
        )

        worker.start_mission(
            vessel,
            legs,
            wind,
            300.0
        ).result(timeout=5.0)

        require(
            "Advanced mission started",
            worker.get_state()["status"] == "RUNNING"
        )

        check(
            "Production energy threshold preserved",
            worker.get_state()[
                "energy_threshold_wh"
            ] == 0.05
        )

        check(
            "Original mandatory waypoints preserved",
            worker.get_state()["waypoint_count"] == 2
        )

        print(
            "\n=== ASYNCHRONOUS OPTIMIZATION ===\n"
        )

        require(
            "Genuine optimization submitted",
            wait_until(
                lambda: worker.get_state()[
                    "optimization_pending"
                ],
                timeout=5.0
            )
        )

        pending_state = worker.get_state()

        initial_time = pending_state["time_s"]

        print(
            "Optimization pending at simulation time:",
            initial_time
        )

        progressed = wait_until(
            lambda: (
                worker.get_state()["time_s"]
                >= initial_time + 0.2
            ),
            timeout=5.0
        )

        check(
            "Navigation advances after submission",
            progressed
        )

        check(
            "Original vessel remains isolated",
            vessel.time == 0.0
        )

        print(
            "\nWaiting for genuine optimization result..."
        )

        def comparison_available():

            diagnostics = worker.get_diagnostics()

            return bool(
                diagnostics.get("energy_history", [])
            )

        require(
            "Genuine energy comparison received",
            wait_until(
                comparison_available,
                timeout=45.0
            )
        )

        diagnostics = worker.get_diagnostics()

        comparison = diagnostics[
            "energy_history"
        ][0]

        print("\nGenuine energy comparison:")

        for key, value in comparison.items():

            print(f"{key}: {value}")

        check(
            "Request identity valid",
            comparison["identity_valid"]
        )

        check(
            "Forecast revision valid",
            comparison["revision_valid"]
        )

        check(
            "Optimization result timing valid",
            comparison["timing_valid"]
        )

        check(
            "Incumbent energy evaluation available",
            comparison.get(
                "incumbent_final_energy_wh"
            ) is not None
        )

        check(
            "Candidate energy evaluation available",
            comparison.get(
                "candidate_final_energy_wh"
            ) is not None
        )

        check(
            "Mission remains running",
            worker.get_state()["status"] == "RUNNING"
        )

        print("\n=== ENERGY POLICY VALIDATION ===\n")

        improvement = comparison.get(
            "improvement_wh"
        )

        threshold = comparison.get(
            "threshold_wh"
        )

        check(
            "Energy improvement is finite",
            improvement is not None
            and math.isfinite(improvement)
        )

        check(
            "Energy comparison threshold correct",
            threshold == 0.05
        )

        if improvement is not None:

            print(
                "Predicted improvement [Wh]:",
                improvement
            )

            print(
                "Acceptance threshold [Wh]:",
                threshold
            )

        check(
            "No mission risk reported",
            not comparison.get("mission_risk", False)
        )

        print("\n=== COMMAND RESPONSIVENESS ===\n")

        started = time.monotonic()

        check(
            "Pause command accepted",
            worker.pause().result(timeout=3.0)
        )

        pause_ms = (
            time.monotonic() - started
        ) * 1000

        paused = worker.get_state()

        check(
            "Paused status published",
            paused["status"] == "PAUSED"
        )

        time.sleep(0.5)

        check(
            "Paused physical state frozen",
            physical(worker.get_state())
            == physical(paused)
        )

        check(
            "Resume accepted",
            worker.resume().result(timeout=3.0)
        )

        check(
            "Navigation resumes",
            wait_until(
                lambda: (
                    worker.get_state()["time_s"]
                    >= paused["time_s"] + 0.3
                ),
                timeout=5.0
            )
        )

        started = time.monotonic()

        check(
            "Abort accepted",
            worker.abort().result(timeout=3.0)
        )

        abort_ms = (
            time.monotonic() - started
        ) * 1000

        aborted = worker.get_state()

        time.sleep(0.5)

        final = worker.get_state()

        check(
            "Aborted status preserved",
            final["status"] == "ABORTED"
        )

        check(
            "Aborted physical state frozen",
            physical(final) == physical(aborted)
        )

        check(
            "No route activation after abort",
            final["route_activations"]
            == aborted["route_activations"]
        )

        check(
            "Battery energy accounting balanced",
            abs(
                final["battery"][
                    "energy_balance_error_wh"
                ]
            ) < 1e-7
        )

        print("\n=== PERFORMANCE SUMMARY ===\n")

        print(
            "Pause acknowledgement [ms]:",
            pause_ms
        )

        print(
            "Abort acknowledgement [ms]:",
            abort_ms
        )

        print(
            "Simulation time [s]:",
            final["time_s"]
        )

        print(
            "Battery gain [Wh]:",
            final["battery_gain_wh"]
        )

        print(
            "Final SOC [%]:",
            final["soc_percent"]
        )

        print(
            "Route activations:",
            final["route_activations"]
        )

        print_metrics(final)

    finally:

        print("\n=== ORDERED SHUTDOWN ===\n")

        if worker is not None:

            navigation_closed = worker.close(
                timeout=5.0
            )

            check(
                "Navigation shutdown completed",
                navigation_closed
            )

            check(
                "Navigation thread terminated",
                not worker.is_alive
            )

        else:

            navigation_closed = True

        # Stop the navigation owner before
        # closing its optimization process.
        if navigation_closed:

            optimizer.close()

            check(
                "Optimization close returned",
                True
            )

        else:

            check(
                "Safe optimization cleanup possible",
                False
            )

            print(
                "WARNING: Navigation thread is still alive."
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

    multiprocessing.freeze_support()

    run_tests()
