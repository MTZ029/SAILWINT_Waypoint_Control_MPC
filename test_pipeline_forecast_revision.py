
"""Tests for forecast revision propagation through the planning pipeline."""

from dataclasses import replace
from multiprocessing import freeze_support

from async_optimization_worker import WindSnapshot

from async_planning_pipeline import (
    PlanningPipeline,
    make_request,
    run_pipeline
)

from test_future_state_predictor import make_active
from test_async_planning_pipeline import wait
from safe_route_switching import signature


def check(name, condition):
    assert condition, name
    print(name + ": PASSED")


def main():

    wind = WindSnapshot()
    active = make_active(wind)
    before = signature(active)

    job = make_request(
        1, 1, active, wind, 5., 300.,
        forecast_revision=7,
        speeds=(1.,),
        detour_fraction=0.
    )

    check(
        "Request forecast identity",
        job.forecast_revision == 7
    )

    check(
        "Revision separated from optimizer settings",
        "forecast_revision" not in job.settings
    )

    result = run_pipeline(job)

    check(
        "Synchronous pipeline revision propagation",
        result["status"] == "READY"
        and result["forecast_revision"] == 7
    )

    check(
        "Original navigation state preserved",
        signature(active) == before
    )

    default_job = make_request(
        2, 1, active, wind, 5., 300.,
        speeds=(1.,),
        detour_fraction=0.
    )

    check(
        "Backward-compatible default revision",
        default_job.forecast_revision == 0
    )

    for invalid in (-1, 1.5, True, None, "7"):

        try:
            make_request(
                3, 1, active, wind, 5., 300.,
                forecast_revision=invalid
            )
        except ValueError:
            pass
        else:
            raise AssertionError(
                f"Invalid revision accepted: {invalid}"
            )

    print("Invalid forecast revisions rejected: PASSED")

    with PlanningPipeline() as worker:

        worker.submit(job)
        result, _, _ = wait(worker)

        check(
            "Independent process revision propagation",
            result["status"] == "READY"
            and result["forecast_revision"] == 7
        )

        worker.submit(
            replace(
                job,
                request_id=4,
                forecast_revision=8,
                latency=120.
            )
        )

        result, _, _ = wait(worker)

        check(
            "No-request revision propagation",
            result["status"] == "NO_REQUEST"
            and result["forecast_revision"] == 8
        )

        worker.submit(
            replace(
                job,
                request_id=5,
                forecast_revision=9,
                settings=dict(speeds=(-1.,))
            )
        )

        result, _, _ = wait(worker)

        check(
            "Worker exception revision propagation",
            result["status"] == "ERROR"
            and result["forecast_revision"] == 9
        )

        worker.submit(
            replace(
                job,
                request_id=6,
                forecast_revision=10
            )
        )

        result, _, _ = wait(worker)

        check(
            "Worker recovery with new forecast revision",
            result["status"] == "READY"
            and result["request_id"] == 6
            and result["forecast_revision"] == 10
        )

    check(
        "Historical request revision preserved",
        job.forecast_revision == 7
    )

    print("ALL PIPELINE FORECAST REVISION TESTS PASSED")


if __name__ == "__main__":
    freeze_support()
    main()
