
"""Deterministic tests for adaptive MPC supervisor scheduling."""

import math

from dataclasses import replace

from adaptive_latency import LatencyParameters
from async_mpc_supervisor import AsyncMPCSupervisor
from safe_route_switching import signature

from test_async_mpc_supervisor import setup, advance


def check(name, condition):

    assert condition, name

    print(name + ": PASSED")


def close(a, b):

    return math.isclose(
        a,
        b,
        rel_tol=0.,
        abs_tol=1e-8
    )


def make_supervisor(adaptive=True):

    active, wind, old_worker, old_supervisor = setup()

    # Create an independent controlled worker.
    worker = type(old_worker)()

    supervisor = AsyncMPCSupervisor(
        worker,
        deadline=old_supervisor.deadline,
        interval=old_supervisor.interval,
        latency=old_supervisor.latency,
        policy=old_supervisor.policy,
        adaptive_latency=adaptive,
        **old_supervisor.settings
    )

    supervisor.tick(active, wind, 1)

    return active, wind, worker, supervisor


def inject_result(
    worker,
    status="INFEASIBLE",
    latency=20.,
    revision=0,
    request_id=1,
    mission_version=1
):

    worker.result = dict(
        request_id=request_id,
        mission_version=mission_version,
        forecast_revision=revision,
        status=status,
        reason="Injected test result",
        latency_seconds=latency
    )


def main():

    # -----------------------------------------------------
    # Fixed-horizon compatibility.
    # -----------------------------------------------------

    a, w, p, s = make_supervisor(False)

    check(
        "Fixed mode remains available",
        s.latency_estimator is None
        and close(s.prediction_horizon, s.latency)
    )

    inject_result(p, latency=20.)

    s.tick(a, w, 1)

    check(
        "Fixed mode ignores adaptive measurements",
        close(s.prediction_horizon, s.latency)
        and s.latency_history == []
    )

    # -----------------------------------------------------
    # Initial adaptive request.
    # -----------------------------------------------------

    a, w, p, s = make_supervisor()

    check(
        "Adaptive mode initializes estimator",
        s.latency_estimator is not None
        and s.latency_estimator.observations == 0
    )

    check(
        "Initial request uses initial horizon",
        close(p.job.latency, s.latency)
        and close(s.pending[4], s.latency)
    )

    check(
        "Initial activation time is frozen",
        close(
            s.pending[2],
            a.vessel.time + p.job.latency
        )
    )

    # -----------------------------------------------------
    # Completed optimization updates the estimator.
    # -----------------------------------------------------

    before = signature(a)

    inject_result(p, latency=20.)

    s.tick(a, w, 1)

    check(
        "Completed optimization latency recorded",
        s.latency_estimator.observations == 1
        and s.latency_history[-1]["included"]
    )

    check(
        "Prediction horizon increases after expensive solve",
        close(s.prediction_horizon, 22.)
    )

    check(
        "Latency update preserves navigation state",
        signature(a) == before
    )

    # -----------------------------------------------------
    # Next request uses the updated horizon.
    # -----------------------------------------------------

    advance(a, w, s.next_plan)

    s.tick(a, w, 1)

    check(
        "Next request uses adaptive horizon",
        p.count == 2
        and close(p.job.latency, 22.)
        and close(s.pending[4], 22.)
    )

    check(
        "Adaptive activation time calculated correctly",
        close(
            s.pending[2],
            a.vessel.time + 22.
        )
    )

    # -----------------------------------------------------
    # A ready candidate retains its original activation.
    # -----------------------------------------------------

    a, w, p, s = make_supervisor()

    original_due = s.pending[2]

    p.finish()

    p.result["latency_seconds"] = 20.

    s.tick(a, w, 1)

    check(
        "Ready candidate updates future horizon",
        close(s.prediction_horizon, 22.)
    )

    check(
        "Ready candidate retains original activation",
        s.candidate is not None
        and close(
            s.candidate["activation_time"],
            original_due
        )
    )

    advance(a, w, original_due)

    s.tick(a, w, 1)

    check(
        "Candidate activates at original scheduled time",
        s.events[-1]["status"] == "ACCEPTED"
    )

    # -----------------------------------------------------
    # Exclude incomplete or invalid measurements.
    # -----------------------------------------------------

    cases = (
        ("Worker exception", dict(status="ERROR")),
        ("Predicted completion", dict(status="NO_REQUEST")),
        ("Wrong request ID", dict(request_id=99)),
        ("Wrong mission version", dict(mission_version=99)),
        ("Wrong forecast revision", dict(revision=99)),
        ("Negative latency", dict(latency=-1.)),
        ("Nonfinite latency", dict(latency=float("nan"))),
        ("Boolean latency", dict(latency=True)),
        ("Missing latency", dict(latency=None))
    )

    for name, options in cases:

        a, w, p, s = make_supervisor()

        before = s.prediction_horizon

        inject_result(p, **options)

        s.tick(a, w, 1)

        check(
            name + " excluded",
            s.latency_estimator.observations == 0
            and close(s.prediction_horizon, before)
            and not s.latency_history[-1]["included"]
        )

    # -----------------------------------------------------
    # Completed nonlinear rejection remains useful.
    # -----------------------------------------------------

    a, w, p, s = make_supervisor()

    inject_result(
        p,
        status="REJECT",
        latency=20.
    )

    s.tick(a, w, 1)

    check(
        "Completed nonlinear rejection contributes latency",
        s.latency_estimator.observations == 1
        and close(s.prediction_horizon, 22.)
    )

    # -----------------------------------------------------
    # Stale forecast results may provide timing information
    # but must never activate an outdated route.
    # -----------------------------------------------------

    a, w, p, s = make_supervisor()

    new_wind = replace(
        w,
        speed=w.speed + 1.
    )

    advance(a, w, 1.)

    s.tick(a, new_wind, 1)

    before = signature(a)

    p.finish()

    p.result["latency_seconds"] = 20.

    s.tick(a, new_wind, 1)

    check(
        "Stale completed result contributes valid latency",
        s.latency_estimator.observations == 1
        and s.latency_history[-1]["included"]
    )

    check(
        "Stale candidate cannot activate",
        signature(a) == before
        and s.candidate is None
        and any(
            event["status"] == "REJECTED"
            and "Stale" in event["reason"]
            for event in s.events
        )
    )

    check(
        "Replacement uses new forecast and adaptive horizon",
        p.count == 2
        and p.job.forecast_revision == 1
        and close(p.job.latency, 22.)
    )

    # -----------------------------------------------------
    # Mission version change resets estimator.
    # -----------------------------------------------------

    a, w, p, s = make_supervisor()

    inject_result(p, latency=20.)

    s.tick(a, w, 1)

    check(
        "Estimator learned before mission change",
        s.latency_estimator.observations == 1
    )

    s.tick(a, w, 2)

    check(
        "New mission resets adaptive estimator",
        s.latency_estimator.observations == 0
        and close(s.prediction_horizon, s.latency)
    )

    check(
        "New mission request uses initial horizon",
        p.job.mission_version == 2
        and close(p.job.latency, s.latency)
    )

    # -----------------------------------------------------
    # Maximum horizon remains bounded.
    # -----------------------------------------------------

    a, w, p, s = make_supervisor()

    inject_result(p, latency=40.)

    s.tick(a, w, 1)

    check(
        "Supervisor respects maximum horizon",
        close(s.prediction_horizon, 25.)
    )

    check(
        "Excessive latency recorded in diagnostics",
        s.latency_history[-1]["upper_bound_limited"]
    )

    print()
    print("ALL ADAPTIVE SUPERVISOR TESTS PASSED")


if __name__ == "__main__":
    main()
