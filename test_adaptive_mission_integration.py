"""Validate adaptive mission integration and fractional boundaries."""

import math

from copy import deepcopy
from pathlib import Path

from async_spatial_regression import output_root

from future_state_predictor import predict_future
from sampling_grid import align_horizon

from numerical_state_equivalence import equivalent_signatures

from safe_route_switching import signature

from test_adaptive_supervisor import (
    make_supervisor,
    inject_result
)


def check(name, condition):

    assert condition, name

    print(name + ": PASSED")


def advance_to_boundary(active, wind, target):

    steps = []

    while (
        active.status == "RUNNING"
        and active.vessel.time < target - 1e-9
    ):

        before = active.vessel.time

        dt = min(.1, target-before)

        active.step(wind, dt)

        elapsed = active.vessel.time-before

        if active.status == "RUNNING" and elapsed <= 0:
            raise RuntimeError("Navigation stalled")

        steps.append(elapsed)

    return steps


def main():

    # -----------------------------------------------------
    # 1. Separate experimental output directories.
    # -----------------------------------------------------

    check(
        "Fixed reference directory preserved",
        output_root(False)
        == Path("data/async_spatial_regression")
    )

    check(
        "Adaptive output directory isolated",
        output_root(True)
        == Path("data/async_spatial_regression_adaptive")
    )

    # -----------------------------------------------------
    # 2. Fractional prediction horizons.
    # -----------------------------------------------------

    horizons = (
        3.027,
        5.123456,
        7.397,
        10.2586191,
        13.1738,
        14.88003,
        24.9999
    )

    for horizon in horizons:

        a, w, p, s = make_supervisor()

        before = signature(a)

        predicted = predict_future(a, w, horizon)

        check(
            f"Prediction isolation H={horizon}",
            signature(a) == before
        )

        actual = deepcopy(a)

        target = actual.vessel.time + horizon

        steps = advance_to_boundary(
            actual,
            w,
            target
        )

        check(
            f"Activation clock H={horizon}",
            actual.status == "RUNNING"
            and math.isclose(
                actual.vessel.time,
                target,
                rel_tol=0.,
                abs_tol=1e-9
            )
        )

        check(
            f"Numerical equivalence H={horizon}",
            equivalent_signatures(
                signature(actual),
                signature(predicted)
            )
        )

        check(
            f"Integration step bounds H={horizon}",
            all(
                0 < dt <= .1+1e-9
                for dt in steps
            )
        )

        check(
            f"Fractional step present H={horizon}",
            any(
                0 < dt < .1-1e-8
                for dt in steps
            )
        )

    # -----------------------------------------------------
    # 3. Fractional horizon through actual supervisor.
    # -----------------------------------------------------

    a, w, p, s = make_supervisor()

    inject_result(
        p,
        latency=12.345
    )

    s.tick(a, w, 1)

    selected = s.prediction_horizon

    check(
        "Estimator generates fractional horizon",
        not math.isclose(
            selected/.1,
            round(selected/.1),
            rel_tol=0.,
            abs_tol=1e-8
        )
    )

    advance_to_boundary(a, w, s.next_plan)

    s.tick(a, w, 1)

    aligned = align_horizon(selected)
    check("Upward alignment", selected < aligned < selected + .1)
    check("Independent grid check", math.isclose(aligned, math.ceil(selected * 10) / 10, abs_tol=1e-9))
    check(
        "Aligned horizon submitted",
        p.count == 2
        and math.isclose(
            p.job.latency,
            aligned,
            abs_tol=1e-9
        )
    )

    activation = s.pending[2]
    check("Frozen aligned horizon", math.isclose(s.pending[4], aligned, abs_tol=1e-9))
    check("Aligned activation clock", math.isclose(activation, a.vessel.time + aligned, abs_tol=1e-9))
    predicted = predict_future(a, w, aligned)
    before = signature(a)

    p.finish()
    check("Worker prediction matches reference", equivalent_signatures(signature(p.result["predicted"]), signature(predicted)))

    p.result["latency_seconds"] = 2.123

    s.tick(a, w, 1)

    check(
        "Aligned activation time preserved",
        s.candidate is not None
        and math.isclose(
            s.candidate["activation_time"],
            activation,
            abs_tol=1e-9
        )
    )

    check("Planning preserves active state", signature(a) == before)
    steps = advance_to_boundary(a, w, activation)
    check("No fractional activation steps", bool(steps) and all(math.isclose(dt, .1, rel_tol=0., abs_tol=1e-8) for dt in steps))
    check("Aligned state equivalence", equivalent_signatures(signature(a), signature(predicted)))

    s.tick(a, w, 1)

    check(
        "Aligned candidate successfully activated",
        s.events[-1]["status"] == "ACCEPTED"
    )

    # -----------------------------------------------------
    # 4. Old mission computation cannot contaminate
    #    the newly reset latency estimator.
    # -----------------------------------------------------

    a, w, p, s = make_supervisor()

    check(
        "Old mission has outstanding request",
        s.pending is not None
        and p.job.mission_version == 1
    )

    s.tick(a, w, 2)

    check(
        "New mission waits for old worker to drain",
        p.count == 1
        and s.latency_estimator.observations == 0
    )

    inject_result(
        p,
        latency=24.,
        mission_version=1
    )

    s.tick(a, w, 2)

    check(
        "Old mission latency excluded",
        s.latency_estimator.observations == 0
        and not s.latency_history[-1]["included"]
    )

    check(
        "New mission retains initial horizon",
        math.isclose(
            s.prediction_horizon,
            s.latency,
            abs_tol=1e-9
        )
    )

    check(
        "New mission request submitted correctly",
        p.count == 2
        and p.job.mission_version == 2
        and math.isclose(
            p.job.latency,
            s.latency,
            abs_tol=1e-9
        )
    )

    # A legitimate fractional boundary must still be supported.
    a, w, p, s = make_supervisor()
    steps = advance_to_boundary(a, w, a.vessel.time + .245)
    check("Fractional terminal-like boundary preserved",
          len(steps) == 3 and math.isclose(steps[-1], .045, abs_tol=1e-9))

    # A rounded duration alone does not align an off-grid absolute clock.
    a, w, p, s = make_supervisor()
    a.step(w, .037)
    target = a.vessel.time + align_horizon(5.123)
    check("Off-grid absolute activation limitation exposed",
          not math.isclose(target * 10, round(target * 10), abs_tol=1e-8))

    print()
    print("ALL ADAPTIVE MISSION INTEGRATION TESTS PASSED")


if __name__ == "__main__":
    main()
