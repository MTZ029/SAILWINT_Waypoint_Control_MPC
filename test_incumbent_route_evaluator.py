"""Standalone incumbent route evaluator regression."""

from copy import deepcopy
import math

from async_optimization_worker import WindSnapshot
from future_state_predictor import predict_future
from test_future_state_predictor import make_active
from test_future_state_predictor import signature

from incumbent_route_evaluator import evaluate_incumbent


def main():
    passed = 0

    def check(name, condition):
        nonlocal passed
        assert condition, name
        passed += 1
        print(f"{name}: PASSED", flush=True)

    for name, wind in (
        ("Uniform wind", WindSnapshot()),
        (
            "Spatial wind",
            WindSnapshot(speed=5, center=-30),
        ),
    ):
        print("\n" + "=" * 65)
        print(name)
        print("=" * 65)

        active = make_active(wind)

        original = deepcopy(signature(active))
        original_legs = active.legs

        result = evaluate_incumbent(
            active,
            wind,
            deadline=300.0,
        )

        print(result, flush=True)

        check(
            "Incumbent feasible",
            result["status"] == "FEASIBLE",
        )

        check(
            "Original navigation unchanged",
            signature(active) == original
            and active.legs == original_legs,
        )

        check(
            "Ordered mandatory arrivals",
            result["arrivals"] == ((0, 15), (10, 60)),
        )

        check(
            "Deadline respected",
            result["arrival_time"] <= 300.0,
        )

        check(
            "Battery energy accounting",
            math.isclose(
                result["net_energy_wh"],
                result["initial_energy_wh"]
                - result["final_energy_wh"],
                rel_tol=0.0,
                abs_tol=1e-10,
            ),
        )

        check(
            "No additional unmet demand",
            result["additional_unmet_demand_wh"] <= 1e-8,
        )

        check(
            "Minimum battery energy valid",
            0 <= result["minimum_energy_wh"]
            <= min(
                result["initial_energy_wh"],
                result["final_energy_wh"],
            ),
        )

        reference = predict_future(
            active,
            wind,
            300.0 - active.vessel.time,
        )

        check(
            "Independent prediction completed",
            reference.status == "SUCCESS",
        )

        check(
            "Final energy equivalence",
            math.isclose(
                result["final_energy_wh"],
                reference.vessel.battery.energy_wh,
                rel_tol=0.0,
                abs_tol=1e-10,
            ),
        )

        check(
            "Arrival time equivalence",
            math.isclose(
                result["arrival_time"],
                reference.vessel.time,
                rel_tol=0.0,
                abs_tol=1e-8,
            ),
        )

        short = evaluate_incumbent(
            active,
            wind,
            deadline=active.vessel.time + 1.0,
        )

        check(
            "Insufficient mission time rejected",
            short["status"] == "INFEASIBLE",
        )

        reserve = evaluate_incumbent(
            active,
            wind,
            deadline=300.0,
            minimum_energy_wh=(
                active.vessel.battery.energy_wh + 1.0
            ),
        )

        check(
            "Insufficient battery reserve rejected",
            reserve["status"] == "INFEASIBLE",
        )

        progressed = predict_future(
            active,
            wind,
            30.0,
        )

        check(
            "First waypoint already reached",
            tuple(progressed.arrivals) == ((0, 15),),
        )

        progressed_before = deepcopy(signature(progressed))

        remaining = evaluate_incumbent(
            progressed,
            wind,
            deadline=300.0,
        )

        check(
            "Remaining route evaluated",
            remaining["status"] == "FEASIBLE"
            and remaining["remaining_waypoints"]
            == ((10, 60),),
        )

        check(
            "Waypoint history preserved",
            remaining["arrivals"] == ((0, 15), (10, 60)),
        )

        check(
            "Progressed navigation unchanged",
            signature(progressed) == progressed_before,
        )

        def invalid_wind(x, y, t):
            raise ValueError("Injected forecast error")

        error = evaluate_incumbent(
            active,
            invalid_wind,
            deadline=300.0,
        )

        check(
            "Evaluation error distinguished",
            error["status"] == "ERROR",
        )

        check(
            "Original state preserved after all evaluations",
            signature(active) == original
            and active.legs == original_legs,
        )

    print("\n" + "=" * 65)
    print(f"TOTAL CHECKS PASSED: {passed} / 36")
    print("ALL INCUMBENT ROUTE EVALUATOR TESTS PASSED")


if __name__ == "__main__":
    main()
