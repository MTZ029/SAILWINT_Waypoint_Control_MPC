
"""Validate the recoverable adapter with genuine MPC planning."""

from multiprocessing import freeze_support
from time import perf_counter, sleep

import os
import math

from recoverable_planning_pipeline import (
    RecoverablePlanningPipeline
)

from worker_timeout_policy import (
    WorkerTimeoutParameters
)

from async_planning_pipeline import (
    make_request,
    run_pipeline
)

from async_optimization_worker import WindSnapshot

from future_state_predictor import (
    ActiveNavigation,
    Leg
)

from coupled_vessel_model_advanced import (
    CoupledVessel
)

from steady_state_optimizer_advanced import (
    optimize_trim
)

from safe_route_switching import Policy, activate

from safe_route_switching import signature

from numerical_state_equivalence import (
    equivalent_signatures
)


def check(name, condition):

    assert condition, name

    print(name + ": PASSED", flush=True)


def wait_result(worker, timeout=50.):

    start = perf_counter()

    maximum_poll = 0.

    ticks = 0

    while perf_counter() - start < timeout:

        tick = perf_counter()

        result = worker.poll()

        maximum_poll = max(
            maximum_poll,
            perf_counter() - tick
        )

        ticks += 1

        if result is not None:

            return result, maximum_poll, ticks

        sleep(.01)

    raise AssertionError(
        "Planning result not received"
    )


def main():

    wind = WindSnapshot(
        speed=7.,
        direction=270.
    )

    trim = optimize_trim(
        0.,
        1.,
        7.,
        270.,
        initial_soc=80.
    )

    assert trim is not None

    vessel = CoupledVessel(
        trim["state"],
        initial_soc=80.
    )

    start = (
        vessel.state.x,
        vessel.state.y
    )

    target = (
        start[0],
        start[1] + 60.
    )

    active = ActiveNavigation(
        vessel,
        (
            Leg(
                start,
                target,
                1.,
                True
            ),
        )
    )

    before = signature(active)

    job = make_request(
        1,
        1,
        active,
        wind,
        15.,
        180.,
        Policy(),
        forecast_revision=0,
        speeds=(1.,),
        beam_width=1,
        detour_fraction=0.,
        samples=2,
        horizon=30.,
        reserve=10.
    )

    # Synchronous reference using identical mathematics.

    reference = run_pipeline(job)

    check(
        "Reference MPC computation successful",
        reference["status"] == "READY"
    )

    parameters = WorkerTimeoutParameters(
        hard_timeout_s=40.,
        retry_delay_s=2.,
        maximum_consecutive_recoveries=3
    )

    with RecoverablePlanningPipeline(
        parameters
    ) as worker:

        check(
            "Recoverable pipeline initially available",
            worker.can_submit()
        )

        worker.submit(job)

        check(
            "Pipeline running independently",
            worker.state == "RUNNING"
        )

        result, maximum_poll, ticks = wait_result(
            worker
        )

        print(
            "Worker status:",
            result.get("status")
        )

        print(
            "Worker reason:",
            result.get("reason")
        )

        check(
            "Genuine MPC computation successful",
            result["status"] == "READY"
        )

        check(
            "Optimization executed in independent process",
            result["pid"] != os.getpid()
        )

        check(
            "Request identity preserved",
            result["request_id"] == 1
        )

        check(
            "Mission identity preserved",
            result["mission_version"] == 1
        )

        check(
            "Forecast identity preserved",
            result["forecast_revision"] == 0
        )

        check(
            "Initial worker generation preserved",
            result["worker_generation"] == 0
        )

        check(
            "Prediction activation time preserved",
            math.isclose(
                result["activation_time"],
                reference["activation_time"],
                abs_tol=1e-10,
                rel_tol=0.
            )
        )

        check(
            "Predicted state matches reference",
            equivalent_signatures(
                signature(result["predicted"]),
                signature(reference["predicted"])
            )
        )

        check(
            "Validated arrival time matches reference",
            math.isclose(
                result["decision"]["arrival_time"],
                reference["decision"]["arrival_time"],
                abs_tol=1e-8,
                rel_tol=0.
            )
        )

        check(
            "Validated final energy matches reference",
            math.isclose(
                result["decision"]["final_energy_wh"],
                reference["decision"]["final_energy_wh"],
                abs_tol=1e-8,
                rel_tol=0.
            )
        )

        check(
            "Original navigation state unchanged",
            equivalent_signatures(
                before,
                signature(active)
            )
        )

        check(
            "Latency measurement available",
            math.isfinite(
                result["latency_seconds"]
            )
            and result["latency_seconds"] >= 0.
        )

        check(
            "Successful completion recorded",
            worker.watchdog.total_completions == 1
        )

        check(
            "No unexpected worker failures",
            worker.watchdog.total_failures == 0
        )

        check(
            "Pipeline available after completion",
            worker.can_submit()
        )

        # Validate that the returned route can be
        # activated on its matching predicted state.

        predicted = result["predicted"]

        accepted = activate(
            predicted,
            result["decision"],
            1,
            1
        )

        check(
            "Recovered pipeline result supports activation",
            accepted
        )

        print("\nPlanning diagnostics:")

        for key in (
            "prediction_seconds",
            "optimization_seconds",
            "validation_seconds",
            "pipeline_seconds",
            "latency_seconds"
        ):

            print(
                key,
                ":",
                result.get(key)
            )

        print("Polling iterations:", ticks)

        print(
            "Maximum polling duration:",
            maximum_poll,
            "seconds"
        )

        print(
            "Worker summary:",
            worker.get_summary()
        )

    check(
        "Recoverable planning pipeline closed",
        worker.state == "CLOSED"
    )

    print(
        "\nALL RECOVERABLE PLANNING PIPELINE TESTS PASSED"
    )


if __name__ == "__main__":

    freeze_support()

    main()
