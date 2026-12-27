"""Final deterministic timing policy verification."""

import math
from copy import deepcopy

from safe_route_switching import Policy, signature
from test_adaptive_supervisor import make_supervisor
from test_async_mpc_supervisor import advance
from test_future_state_predictor import make_active
from async_optimization_worker import WindSnapshot
from future_state_predictor import predict_future
from sampling_grid import align_horizon


results = []


def check(name, condition):
    passed = bool(condition)
    results.append((name, passed))
    print(f"{name}: {'PASSED' if passed else 'FAILED'}")
    assert passed, name


def close(a, b):
    return math.isclose(
        a, b, rel_tol=0.0, abs_tol=1e-8
    )


def main():

    print("\n=== E7 FINAL TIMING VERIFICATION ===\n")

    # A. Confirm existing production policy.

    policy = Policy()

    check(
        "Production lateness tolerance is 2 seconds",
        close(policy.max_late_s, 2.0)
    )

    # B. Nominal activation positive control.

    a, w, p, s = make_supervisor(False)

    due = s.pending[2]

    p.finish()
    s.tick(a, w, 1)

    check(
        "Nominal candidate prepared",
        s.candidate is not None
    )

    advance(a, w, due)
    s.tick(a, w, 1)

    check(
        "Nominal candidate activates",
        any(
            e["status"] == "ACCEPTED"
            for e in s.events
        )
    )

    # C. Otherwise nominal candidate delivered too late.

    a, w, p, s = make_supervisor(False)

    due = s.pending[2]

    p.finish()

    advance(a, w, due + policy.max_late_s + 0.1)

    before = deepcopy(signature(a))

    s.tick(a, w, 1)

    check(
        "Late result exceeds permitted tolerance",
        a.vessel.time - due > policy.max_late_s
    )

    check(
        "Late result never activates",
        not any(
            e["status"] == "ACCEPTED"
            for e in s.events
        )
    )

    check(
        "Late result explicitly rejected",
        any(
            e["status"] == "REJECTED"
            for e in s.events
        )
    )

    check(
        "Late result preserves navigation state",
        signature(a) == before
    )

    check(
        "Expired candidate discarded",
        s.candidate is None
    )

    print("Late-result events:", s.events)

    # D. Incorrect activation timestamp.

    a, w, p, s = make_supervisor(False)

    due = s.pending[2]

    p.finish()

    p.result["activation_time"] = due + 0.5

    before = deepcopy(signature(a))

    s.tick(a, w, 1)

    check(
        "Incorrect activation timestamp rejected",
        any(
            e["status"] == "REJECTED"
            for e in s.events
        )
    )

    check(
        "Invalid timestamp cannot prepare candidate",
        s.candidate is None
    )

    check(
        "Invalid timestamp preserves navigation",
        signature(a) == before
    )

    print("Invalid-timestamp events:", s.events)

    # E. Fractional prediction and clock semantics.

    wind = WindSnapshot()
    active = make_active(wind)

    initial_time = active.vessel.time

    print("Fixture initial vessel time:", initial_time)

    check(
        "Historical fixture starts at 3.5 seconds",
        close(initial_time, 3.5)
    )

    before = deepcopy(signature(active))

    horizon = 5.05

    predicted = predict_future(
        active, wind, horizon
    )

    check(
        "Fractional prediction reaches exact boundary",
        close(
            predicted.vessel.time,
            initial_time + horizon
        )
    )

    check(
        "Elapsed prediction time is correct",
        close(
            predicted.vessel.time - initial_time,
            horizon
        )
    )

    check(
        "Prediction preserves original vessel",
        signature(active) == before
    )

    check(
        "Prediction owns independent vessel",
        predicted.vessel is not active.vessel
    )

    check(
        "Adaptive horizon rounds upward",
        close(align_horizon(13.749821), 13.8)
    )

    check(
        "Aligned horizon remains unchanged",
        close(align_horizon(5.0), 5.0)
    )

    print("\n=== E7 SUMMARY ===")
    print("Checks passed:", sum(p for _, p in results))
    print("Total checks:", len(results))
    print("ALL E7 TIMING CHECKS PASSED")


if __name__ == "__main__":
    main()
