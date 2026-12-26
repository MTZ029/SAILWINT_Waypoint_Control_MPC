import cProfile
import pstats
import math
from dataclasses import replace
from pathlib import Path
from time import perf_counter

from coupled_vessel_model_optimized import CoupledVessel
from steady_state_optimizer_optimized import optimize_trim
from net_energy_segment_optimized import HybridSegmentEvaluator
from net_energy_route_planner_optimized import TransitionAwareRoutePlanner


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
        HybridSegmentEvaluator(wind, samples=2, horizon=30),
        speeds=(0.5, 1.0, 2.0),
        beam_width=3,
        detour_fraction=0.25
    )

    targets = ((0, 120), (40, 240))

    start = perf_counter()
    result = planner.solve(vessel, targets, 590)
    elapsed = perf_counter() - start

    return result, elapsed


def verify(result):
    assert result is not None, "No feasible route"

    assert abs(
        result["energy_wh"] - (-6.424922018462212)
    ) < 1e-6

    assert abs(
        result["arrival_time"] - 475.99356382729246
    ) < 1e-5

    assert result["evaluated_segments"] == 108

    print("Predicted energy:", result["energy_wh"], "Wh")
    print("Predicted arrival:", result["arrival_time"], "s")
    print("Evaluated segments:", result["evaluated_segments"])
    print("NUMERICAL REGRESSION PASSED")


def main():
    out = Path("data/permanent_computational_profiling")
    out.mkdir(parents=True, exist_ok=True)

    print("Starting unprofiled benchmark...", flush=True)

    result, elapsed = run()

    print("Unprofiled runtime:", elapsed, "seconds")
    verify(result)

    print("\nStarting permanent computational profiling...",
          flush=True)

    profiler = cProfile.Profile()

    profiler.enable()
    try:
        result, profiled_elapsed = run()
    finally:
        profiler.disable()
        profiler.dump_stats(str(out / "route_profile.prof"))

    print("Profiled runtime:", profiled_elapsed, "seconds")
    verify(result)

    print("\nTOP 40 FUNCTIONS BY CUMULATIVE TIME")

    stats = pstats.Stats(profiler)
    stats.strip_dirs().sort_stats("cumulative").print_stats(40)

    print("\nTOP 30 FUNCTIONS BY INTERNAL TIME")

    stats.sort_stats("tottime").print_stats(30)

    with (out / "profile_summary.txt").open(
        "w", encoding="utf-8"
    ) as f:
        f.write(f"Unprofiled runtime: {elapsed:.9f} s\n")
        f.write(f"Profiled runtime: {profiled_elapsed:.9f} s\n")
        f.write(f"Predicted energy: {result['energy_wh']}\n")
        f.write(f"Predicted arrival: {result['arrival_time']}\n")
        f.write(f"Evaluated segments: {result['evaluated_segments']}\n")

        f.write("\nCUMULATIVE TIME\n")
        pstats.Stats(profiler, stream=f).strip_dirs().sort_stats(
            "cumulative"
        ).print_stats(60)

        f.write("\nINTERNAL TIME\n")
        pstats.Stats(profiler, stream=f).strip_dirs().sort_stats(
            "tottime"
        ).print_stats(60)

    print("\nProfile saved:", out / "route_profile.prof")
    print("Summary saved:", out / "profile_summary.txt")
    print("ALL PROFILING CHECKS PASSED")


if __name__ == "__main__":
    main()
