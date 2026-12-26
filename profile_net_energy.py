import cProfile
import math
from dataclasses import replace
from pathlib import Path
from time import perf_counter

from coupled_vessel_model import CoupledVessel
from steady_state_optimizer import optimize_trim
from net_energy_segment_v2 import HybridSegmentEvaluator
from net_energy_route_planner_v2 import TransitionAwareRoutePlanner


def wind(x, y, t):
    return {
        "wind_speed_mps": 5 + 3 * math.exp(-((x + 30) / 35)**2),
        "wind_direction_deg": 270.0,
    }


targets = ((0, 120), (40, 240))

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

out = Path("data/computational_profiling")
out.mkdir(parents=True, exist_ok=True)

print("Starting computational profiling...", flush=True)

profiler = cProfile.Profile()
start = perf_counter()

profiler.enable()
try:
    result = planner.solve(vessel, targets, 590)
finally:
    profiler.disable()
    profiler.dump_stats(str(out / "route_profile.prof"))

elapsed = perf_counter() - start

print("Profiling completed")
print("Runtime:", elapsed, "seconds")

if result is not None:
    print("Predicted energy:", result["energy_wh"], "Wh")
    print("Predicted arrival:", result["arrival_time"], "s")
    print("Evaluated segments:", result["evaluated_segments"])
else:
    print("No feasible plan")

print("Profile saved:", out / "route_profile.prof")
