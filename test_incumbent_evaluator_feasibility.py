"""Electrical and dynamic feasibility regression tests."""

from copy import deepcopy
from dataclasses import replace

from async_optimization_worker import WindSnapshot
from coupled_vessel_model_advanced import CoupledVessel
from steady_state_optimizer_advanced import optimize_trim
from future_state_predictor import ActiveNavigation, Leg
from waypoint_guidance_advanced import WaypointGuidance

from test_future_state_predictor import signature
from incumbent_route_evaluator import evaluate_incumbent


def make_calm_navigation(initial_soc=80.0):
    wind = WindSnapshot(speed=0.0, direction=0.0)

    trim = optimize_trim(
        0.0,
        1.0,
        0.0,
        0.0,
        initial_soc=80.0,
    )

    assert trim is not None

    vessel = CoupledVessel(
        replace(trim["state"], x=0.0, y=0.0),
        initial_soc=initial_soc,
    )

    legs = (
        Leg((0, 0), (0, 100), 1.0, True),
    )

    guidance = WaypointGuidance(
        vessel,
        legs[0].start,
        legs[0].end,
        legs[0].speed,
    )

    return ActiveNavigation(vessel, legs, guidance), wind


def main():
    passed = 0

    def check(name, condition):
        nonlocal passed
        assert condition, name
        passed += 1
        print(f"{name}: PASSED", flush=True)

    # --------------------------------------------
    # Test 1: Dynamic battery reserve violation
    # --------------------------------------------

    print("\nTEST 1: DYNAMIC BATTERY RESERVE")

    active, wind = make_calm_navigation()

    before = deepcopy(signature(active))

    initial = active.vessel.battery.energy_wh

    reserve = initial - 0.01

    result = evaluate_incumbent(
        active,
        wind,
        deadline=300.0,
        minimum_energy_wh=reserve,
    )

    print(result, flush=True)

    check(
        "Initially above reserve",
        initial > reserve,
    )

    check(
        "Dynamic reserve violation rejected",
        result["status"] == "INFEASIBLE"
        and result["reason"] == "Battery reserve violated",
    )

    check(
        "Reserve crossed during rollout",
        result["minimum_energy_wh"] < reserve
        and result["rollout_steps"] > 0,
    )

    check(
        "Original navigation preserved",
        signature(active) == before,
    )

    # --------------------------------------------
    # Test 2: Insufficient electrical energy
    # --------------------------------------------

    print("\nTEST 2: ELECTRICAL FEASIBILITY")

    active, wind = make_calm_navigation(
        initial_soc=0.000001,
    )

    before = deepcopy(signature(active))

    result = evaluate_incumbent(
        active,
        wind,
        deadline=300.0,
    )

    print(result, flush=True)

    check(
        "Initially positive stored energy",
        result["initial_energy_wh"] > 0,
    )

    check(
        "Electrical infeasibility rejected",
        result["status"] == "INFEASIBLE",
    )

    check(
        "Original electrical state preserved",
        signature(active) == before,
    )

    # --------------------------------------------
    # Test 3: Unsupported reverse inflow
    # --------------------------------------------

    print("\nTEST 3: REVERSE INFLOW")

    active, wind = make_calm_navigation()

    active.vessel.state = replace(
        active.vessel.state,
        u=-0.5,
    )

    before = deepcopy(signature(active))

    result = evaluate_incumbent(
        active,
        wind,
        deadline=300.0,
    )

    print(result, flush=True)

    check(
        "Reverse inflow rejected",
        result["status"] == "INFEASIBLE",
    )

    check(
        "Original reverse-inflow state preserved",
        signature(active) == before,
    )

    # --------------------------------------------
    # Test 4: Nominal calm-water reference
    # --------------------------------------------

    print("\nTEST 4: NOMINAL CALM REFERENCE")

    active, wind = make_calm_navigation()

    before = deepcopy(signature(active))

    result = evaluate_incumbent(
        active,
        wind,
        deadline=300.0,
    )

    print(result, flush=True)

    check(
        "Nominal calm route feasible",
        result["status"] == "FEASIBLE",
    )

    check(
        "Positive net energy consumption",
        result["net_energy_wh"] > 0,
    )

    check(
        "No additional unmet demand",
        result["additional_unmet_demand_wh"] <= 1e-8,
    )

    check(
        "Original nominal navigation preserved",
        signature(active) == before,
    )

    print("\n" + "=" * 65)
    print(f"TOTAL CHECKS PASSED: {passed} / 13")
    print("ALL INCUMBENT FEASIBILITY TESTS PASSED")


if __name__ == "__main__":
    main()
