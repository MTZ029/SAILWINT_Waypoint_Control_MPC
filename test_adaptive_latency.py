
"""Deterministic tests for adaptive MPC latency estimation."""
"""T_solutionZ"""

from dataclasses import replace
import math

from adaptive_latency import (
    LatencyParameters,
    AdaptiveLatencyEstimator
)


def check(name, condition):

    assert condition, name

    print(name + ": PASSED")


def close(a, b):

    return math.isclose(
        a, b,
        rel_tol=0.,
        abs_tol=1e-10
    )


def main():

    p = LatencyParameters()

    e = AdaptiveLatencyEstimator(p)

    check(
        "Initial prediction horizon",
        close(e.horizon, 15.)
    )

    check(
        "Initial estimator state",
        close(e.estimated_latency, 13.)
        and e.observations == 0
        and e.recent_latencies == ()
    )

    # Increasing computational workload.

    h = e.observe(20.)

    check(
        "Fast response to increasing latency",
        close(e.estimated_latency, 18.6)
    )

    check(
        "Recent maximum protects prediction horizon",
        close(h, 22.)
    )

    # Decreasing computational workload.

    h = e.observe(5.)

    check(
        "Gradual response to decreasing latency",
        close(e.estimated_latency, 14.52)
    )

    check(
        "Recent computational peak retained",
        close(h, 22.)
    )

    e.observe(5.)
    e.observe(5.)

    check(
        "Old computational peak expires",
        e.recent_latencies == (5., 5., 5.)
        and e.horizon < 22.
    )

    # Minimum prediction horizon.

    e.reset()

    for _ in range(100):
        e.observe(0.)

    check(
        "Minimum prediction horizon enforced",
        close(e.horizon, 3.)
    )

    # Maximum prediction horizon.

    e.reset()

    h = e.observe(40.)

    check(
        "Maximum prediction horizon enforced",
        close(h, 25.)
    )

    check(
        "Excessive computational latency reported",
        e.get_summary()["upper_bound_limited"]
    )

    # Invalid observations must not change estimator state.

    before = e.get_summary()

    recent_before = e.recent_latencies

    invalid_observations = (
        -1.,
        float("nan"),
        float("inf"),
        -float("inf"),
        None,
        "5",
        True
    )

    for value in invalid_observations:

        try:
            e.observe(value)

        except ValueError:
            pass

        else:
            raise AssertionError(
                f"Invalid observation accepted: {value}"
            )

    check(
        "Invalid latency observations rejected",
        True
    )

    check(
        "Invalid observations preserve estimator state",
        e.get_summary() == before
        and e.recent_latencies == recent_before
    )

    # Invalid configuration.

    invalid_parameters = (
        dict(minimum_horizon=0.),
        dict(initial_horizon=2.),
        dict(maximum_horizon=30.),
        dict(replanning_interval=20.),
        dict(margin=-1.),
        dict(alpha_up=1.1),
        dict(alpha_down=0.),
        dict(alpha_up=.2, alpha_down=.5),
        dict(window_size=0),
        dict(window_size=True),
        dict(initial_horizon=float("nan"))
    )

    for settings in invalid_parameters:

        try:
            replace(p, **settings)

        except ValueError:
            pass

        else:
            raise AssertionError(
                f"Invalid parameters accepted: {settings}"
            )

    check(
        "Invalid estimator parameters rejected",
        True
    )

    # Reset behavior.

    e.reset()

    check(
        "Estimator reset restores initial state",
        close(e.horizon, 15.)
        and close(e.estimated_latency, 13.)
        and e.observations == 0
        and e.recent_latencies == ()
    )

    # Historical latency replay.
    # Approximate values extracted from mission event times.

    historical = (
        12.6,
        11.3,
        10.7,
        10.6,
        10.4,
        10.5,
        9.9,
        2.8,
        3.2,
        2.2,
        2.1,
        1.9,
        .1
    )

    rows = []

    print()
    print("========== HISTORICAL LATENCY REPLAY ==========")

    print(
        f"{'Request':>8}"
        f"{'Observed':>12}"
        f"{'Used':>12}"
        f"{'Next':>12}"
        f"{'Covered':>12}"
    )

    for index, observed in enumerate(historical, 1):

        # The current request must use only previous
        # latency measurements.

        used_horizon = e.horizon

        covered = observed <= used_horizon

        next_horizon = e.observe(observed)

        rows.append(dict(
            request=index,
            observed=observed,
            used=used_horizon,
            next=next_horizon,
            covered=covered
        ))

        print(
            f"{index:8d}"
            f"{observed:12.3f}"
            f"{used_horizon:12.3f}"
            f"{next_horizon:12.3f}"
            f"{str(covered):>12}"
        )

    print()

    check(
        "Historical replay uses causal measurements",
        close(rows[0]["used"], 15.)
        and all(
            close(rows[i]["used"], rows[i-1]["next"])
            for i in range(1, len(rows))
        )
    )

    check(
        "Historical prediction horizons remain bounded",
        all(
            p.minimum_horizon
            <= row["used"]
            <= p.maximum_horizon
            for row in rows
        )
    )

    check(
        "Historical latency coverage",
        all(row["covered"] for row in rows)
    )

    mean_horizon = sum(
        row["used"] for row in rows
    ) / len(rows)

    check(
        "Historical mean horizon reduced",
        mean_horizon < 15.
    )

    check(
        "Final horizon adapts to lower workload",
        e.horizon < 6.
    )

    check(
        "All historical observations recorded",
        e.observations == len(historical)
    )

    fixed_wait = sum(
        max(0., 15. - row["observed"])
        for row in rows
    )

    adaptive_wait = sum(
        max(0., row["used"] - row["observed"])
        for row in rows
    )

    print()
    print("========== REPLAY SUMMARY ==========")

    print("Fixed mean horizon:", 15.)
    print("Adaptive mean horizon:", mean_horizon)

    print("Fixed cumulative waiting:", fixed_wait)
    print("Adaptive cumulative waiting:", adaptive_wait)

    print(
        "Illustrative waiting reduction (%):",
        100. * (fixed_wait - adaptive_wait) / fixed_wait
    )

    print("Final estimator:", e.get_summary())

    print()
    print("ALL ADAPTIVE LATENCY TESTS PASSED")


if __name__ == "__main__":
    main()
