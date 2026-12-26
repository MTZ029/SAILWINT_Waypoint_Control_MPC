"""Deterministic energy-aware acceptance policy tests."""

from energy_aware_acceptance import (
    EnergyAcceptancePolicy,
    decide_route_acceptance,
)


def evaluation(
    final_energy=801.0,
    status="FEASIBLE",
    initial_energy=800.0,
    targets=((0, 15), (10, 60)),
):
    return {
        "status": status,
        "initial_energy_wh": initial_energy,
        "final_energy_wh": final_energy,
        "remaining_waypoints": targets,
    }


def main():
    passed = 0

    def check(name, condition):
        nonlocal passed
        assert condition, name
        passed += 1
        print(f"{name}: PASSED", flush=True)

    def verify(
        name,
        incumbent,
        candidate,
        accepted,
        reason,
        policy=EnergyAcceptancePolicy(),
        mission_risk=False,
    ):
        decision = decide_route_acceptance(
            incumbent,
            candidate,
            policy,
        )

        print(f"\n{name}: {decision}")

        check(
            name,
            decision["accepted"] == accepted
            and decision["reason"] == reason
            and decision["mission_risk"] == mission_risk,
        )

    incumbent = evaluation()

    verify(
        "Significant improvement",
        incumbent,
        evaluation(801.2),
        True,
        "ENERGY_IMPROVEMENT",
    )

    verify(
        "Insufficient improvement",
        incumbent,
        evaluation(801.01),
        False,
        "INSUFFICIENT_ENERGY_IMPROVEMENT",
    )

    verify(
        "Exactly at threshold",
        incumbent,
        evaluation(801.05),
        True,
        "ENERGY_IMPROVEMENT",
    )

    verify(
        "Inferior candidate",
        incumbent,
        evaluation(800.8),
        False,
        "NO_ENERGY_IMPROVEMENT",
    )

    verify(
        "Identical energy",
        incumbent,
        evaluation(801.0),
        False,
        "NO_ENERGY_IMPROVEMENT",
    )

    verify(
        "Candidate infeasible",
        incumbent,
        evaluation(status="INFEASIBLE"),
        False,
        "CANDIDATE_INFEASIBLE",
    )

    verify(
        "Feasibility improvement",
        evaluation(status="INFEASIBLE"),
        evaluation(800.5),
        True,
        "FEASIBILITY_IMPROVEMENT",
    )

    verify(
        "Both routes infeasible",
        evaluation(status="INFEASIBLE"),
        evaluation(status="INFEASIBLE"),
        False,
        "BOTH_ROUTES_INFEASIBLE",
        mission_risk=True,
    )

    verify(
        "Incumbent evaluation error",
        evaluation(status="ERROR"),
        evaluation(),
        False,
        "EVALUATION_ERROR",
    )

    verify(
        "Candidate evaluation error",
        incumbent,
        evaluation(status="ERROR"),
        False,
        "EVALUATION_ERROR",
    )

    verify(
        "Initial energy mismatch",
        incumbent,
        evaluation(initial_energy=799.0),
        False,
        "INITIAL_ENERGY_MISMATCH",
    )

    verify(
        "Waypoint mismatch",
        incumbent,
        evaluation(targets=((10, 60),)),
        False,
        "WAYPOINT_MISMATCH",
    )

    verify(
        "Nonfinite energy",
        incumbent,
        evaluation(float("nan")),
        False,
        "INVALID_ENERGY_DATA",
    )

    verify(
        "Infinite energy",
        incumbent,
        evaluation(float("inf")),
        False,
        "INVALID_ENERGY_DATA",
    )

    verify(
        "Negative stored energy",
        incumbent,
        evaluation(-1.0),
        False,
        "INVALID_ENERGY_DATA",
    )

    verify(
        "Missing energy data",
        incumbent,
        {"status": "FEASIBLE"},
        False,
        "INVALID_ENERGY_DATA",
    )

    zero_threshold = EnergyAcceptancePolicy(
        minimum_improvement_wh=0.0,
    )

    verify(
        "Zero threshold positive improvement",
        incumbent,
        evaluation(801.0001),
        True,
        "ENERGY_IMPROVEMENT",
        zero_threshold,
    )

    verify(
        "Zero threshold identical energy",
        incumbent,
        evaluation(),
        False,
        "NO_ENERGY_IMPROVEMENT",
        zero_threshold,
    )

    # Actual shared evaluator regression results.
    real_incumbent = evaluation(
        final_energy=801.3026273076706,
        initial_energy=800.1471830956335,
    )

    real_candidate = evaluation(
        final_energy=801.3026501181633,
        initial_energy=800.1471830956335,
    )

    verify(
        "Measured negligible improvement",
        real_incumbent,
        real_candidate,
        False,
        "INSUFFICIENT_ENERGY_IMPROVEMENT",
    )

    decision = decide_route_acceptance(
        real_incumbent,
        real_candidate,
    )

    check(
        "Measured improvement accounting",
        abs(
            decision["improvement_wh"]
            - 0.0000228104927373
        ) < 1e-9,
    )

    for invalid_threshold in (
        -0.01,
        float("nan"),
        float("inf"),
    ):
        rejected = False

        try:
            EnergyAcceptancePolicy(
                minimum_improvement_wh=invalid_threshold,
            )
        except ValueError:
            rejected = True

        check(
            f"Invalid threshold rejected: {invalid_threshold}",
            rejected,
        )

    print("\n" + "=" * 65)
    print(f"TOTAL CHECKS PASSED: {passed} / 23")
    print("ALL ENERGY-AWARE ACCEPTANCE TESTS PASSED")


if __name__ == "__main__":
    main()
