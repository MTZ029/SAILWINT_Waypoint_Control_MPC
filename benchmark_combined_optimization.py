import math
from dataclasses import replace
from time import perf_counter
from contextlib import ExitStack
from unittest.mock import patch

import propeller_model_v3 as prop
import limited_propeller_v2 as limited
import steady_state_optimizer_v2 as trim

from coupled_vessel_model import CoupledVessel
from steady_state_optimizer import optimize_trim
from net_energy_segment_v2 import HybridSegmentEvaluator
from net_energy_route_planner_v2 import TransitionAwareRoutePlanner


def wind(x, y, t):
    return {
        "wind_speed_mps": 5 + 3 * math.exp(-((x + 30) / 35)**2),
        "wind_direction_deg": 270.0,
    }


def run():
    initial = optimize_trim(
        0, 1, wind(0, 0, 0)["wind_speed_mps"],
        270, initial_soc=80
    )["state"]

    vessel = CoupledVessel(
        replace(initial, x=0, y=0),
        initial_soc=80
    )

    planner = TransitionAwareRoutePlanner(
        HybridSegmentEvaluator(
            wind, samples=2, horizon=30
        ),
        speeds=(0.5, 1.0, 2.0),
        beam_width=3,
        detour_fraction=0.25
    )

    start = perf_counter()

    result = planner.solve(
        vessel, ((0, 120), (40, 240)), 590
    )

    elapsed = perf_counter() - start

    assert result is not None, "No feasible route"

    return result, elapsed


def main():
    print("Running original route optimizer...", flush=True)

    original, t1 = run()

    print(f"Original runtime: {t1:.3f} s")
    print(f"Original energy: {original['energy_wh']:.12f} Wh")
    print("Running combined optimized system...", flush=True)

    replacements = {
        "steady_state_optimizer_v2.solve_propeller_rpm":
            prop.solve_propeller_rpm,

        "steady_state_optimizer.optimize_trim":
            trim.optimize_trim,

        "waypoint_guidance_v4.optimize_trim":
            trim.optimize_trim,

        "closed_loop_vessel_controller_v2.optimize_trim":
            trim.optimize_trim,

        "closed_loop_vessel_controller_v2.solve_propeller_rpm":
            prop.solve_propeller_rpm,

        "closed_loop_vessel_controller_v2.calculate_maximum_rpm":
            prop.calculate_maximum_rpm,

        "coupled_vessel_model.limited_propeller":
            limited.limited_propeller,

        "__main__.optimize_trim":
            trim.optimize_trim,
    }

    with ExitStack() as stack:
        for name, function in replacements.items():
            stack.enter_context(patch(name, function))

        optimized, t2 = run()

    energy_error = abs(
        original["energy_wh"] - optimized["energy_wh"]
    )

    arrival_error = abs(
        original["arrival_time"] - optimized["arrival_time"]
    )

    print("\nCOMBINED OPTIMIZATION BENCHMARK")
    print("=" * 60)

    print(f"Original runtime:  {t1:.6f} s")
    print(f"Optimized runtime: {t2:.6f} s")
    print(f"Speedup:           {t1/t2:.3f}x")
    print(f"Runtime reduction: {(1-t2/t1)*100:.2f}%")

    print("\nNUMERICAL COMPARISON")
    print(f"Original energy:  {original['energy_wh']:.12f} Wh")
    print(f"Optimized energy: {optimized['energy_wh']:.12f} Wh")
    print(f"Energy error:     {energy_error:.12e} Wh")

    print(f"Original arrival:  {original['arrival_time']:.9f} s")
    print(f"Optimized arrival: {optimized['arrival_time']:.9f} s")
    print(f"Arrival error:     {arrival_error:.12e} s")

    print(f"Original candidates:  {original['evaluated_segments']}")
    print(f"Optimized candidates: {optimized['evaluated_segments']}")

    for name, result in (
        ("ORIGINAL", original),
        ("OPTIMIZED", optimized)
    ):
        print(f"\n{name} ROUTE")

        for segment in result["segments"]:
            print(
                segment["start"],
                "->",
                segment["end"],
                "| Speed:", segment["speed"],
                "| Energy:", segment["energy_wh"]
            )

    assert abs(
        original["energy_wh"] - (-6.424922018462212)
    ) < 1e-6, "Original reference prediction changed"

    assert energy_error < 1e-6, "Energy regression failed"
    assert arrival_error < 1e-5, "Arrival regression failed"

    assert (
        original["evaluated_segments"]
        == optimized["evaluated_segments"]
    ), "Candidate count changed"

    a = original["segments"]
    b = optimized["segments"]

    assert len(a) == len(b), "Route length changed"

    for x, y in zip(a, b):
        assert x["speed"] == y["speed"]
        assert math.dist(x["start"], y["start"]) < 1e-5
        assert math.dist(x["end"], y["end"]) < 1e-5

    print("\nALL COMBINED OPTIMIZATION TESTS PASSED")


if __name__ == "__main__":
    main()
