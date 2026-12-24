
"""SAILWINT spatial wind-aware route optimization."""

import math
from itertools import product

from wind_field import sample_segment_wind

from route_optimizer import calculate_segment

from speed_optimizer import evaluate_candidate

from energy_model import BATTERY_CAPACITY


# ============================================================
# 1. MISSION PARAMETERS
# ============================================================

START = (0.0, 0.0)
GOAL = (4000.0, 3000.0)

MAX_DURATION = 7200.0

MIN_SPEED = 0.3
MAX_SPEED = 3.0
SPEED_STEP = 0.05

WAYPOINT_STEP = 500

NUMBER_OF_SAMPLES = 20


# ============================================================
# 2. AUTOMATIC WAYPOINT GENERATION
# ============================================================

def generate_waypoints():

    waypoints = []

    for x in range(0, 4001, WAYPOINT_STEP):

        for y in range(0, 3001, WAYPOINT_STEP):

            waypoint = (float(x), float(y))

            if waypoint in (START, GOAL):
                continue

            waypoints.append(waypoint)

    return waypoints


# ============================================================
# 3. SPATIAL SEGMENT ENERGY CALCULATION
# ============================================================

def evaluate_spatial_segment(
    segment,
    samples,
    speed
):

    total_energy = 0.0
    total_duration = 0.0
    maximum_thrust = 0.0
    total_power = 0.0

    for sample in samples:

        result = evaluate_candidate(
            boat_speed=speed,
            boat_heading=segment["heading"],
            wind_speed=sample["wind_speed_mps"],
            wind_direction=sample["wind_direction_deg"],
            distance=sample["distance"],
            max_duration=MAX_DURATION
        )

        # Every sampled operating point must be feasible.
        if not result["feasible"]:
            return None

        total_energy += result["energy_wh"]

        total_duration += result["duration"]

        total_power += result["electrical_power"]

        maximum_thrust = max(
            maximum_thrust,
            result["thrust"]
        )

    if total_duration > MAX_DURATION:
        return None

    if total_energy > BATTERY_CAPACITY:
        return None

    return {
        "speed": speed,
        "distance": segment["distance"],
        "heading": segment["heading"],
        "duration": total_duration,
        "energy_wh": total_energy,
        "maximum_thrust": maximum_thrust,
        "average_power": (
            total_power / len(samples)
        ),
        "maximum_wind": max(
            s["wind_speed_mps"]
            for s in samples
        )
    }


# ============================================================
# 4. PRECOMPUTE SEGMENT SPEED CANDIDATES
# ============================================================

def generate_spatial_candidates(start, end):

    segment = calculate_segment(start, end)

    samples = sample_segment_wind(
        start,
        end,
        number_of_samples=NUMBER_OF_SAMPLES
    )

    candidates = []

    steps = round(
        (MAX_SPEED - MIN_SPEED) / SPEED_STEP
    )

    for i in range(steps + 1):

        speed = round(
            MIN_SPEED + i * SPEED_STEP,
            6
        )

        candidate = evaluate_spatial_segment(
            segment,
            samples,
            speed
        )

        if candidate is not None:

            candidates.append(candidate)

    return candidates


# ============================================================
# 5. OPTIMIZE A GIVEN ROUTE
# ============================================================

def optimize_spatial_route(waypoints):

    candidate_lists = []

    for i in range(len(waypoints) - 1):

        candidates = generate_spatial_candidates(
            waypoints[i],
            waypoints[i + 1]
        )

        if not candidates:
            return None

        candidate_lists.append(candidates)

    best_solution = None

    for combination in product(*candidate_lists):

        total_duration = sum(
            item["duration"]
            for item in combination
        )

        if total_duration > MAX_DURATION:
            continue

        total_energy = sum(
            item["energy_wh"]
            for item in combination
        )

        if total_energy > BATTERY_CAPACITY:
            continue

        if (
            best_solution is None
            or total_energy
            < best_solution["energy_wh"]
        ):

            total_distance = sum(
                item["distance"]
                for item in combination
            )

            best_solution = {
                "waypoints": waypoints,
                "segments": combination,
                "distance": total_distance,
                "duration": total_duration,
                "energy_wh": total_energy,
                "soc": 100 * (
                    1 - total_energy
                    / BATTERY_CAPACITY
                )
            }

    return best_solution


# ============================================================
# 6. AUTOMATIC ROUTE SEARCH
# ============================================================

def search_optimal_route():

    direct_solution = optimize_spatial_route(
        [START, GOAL]
    )

    best_solution = direct_solution

    candidate_waypoints = generate_waypoints()

    feasible_routes = 0

    if direct_solution is not None:
        feasible_routes += 1

    print("\nSEARCHING CANDIDATE WAYPOINTS")
    print("-" * 75)

    for i, waypoint in enumerate(
        candidate_waypoints,
        start=1
    ):

        solution = optimize_spatial_route(
            [START, waypoint, GOAL]
        )

        if solution is not None:

            feasible_routes += 1

            if (
                best_solution is None
                or solution["energy_wh"]
                < best_solution["energy_wh"]
            ):

                best_solution = solution

                print(
                    f"New best route | "
                    f"Waypoint: {waypoint} | "
                    f"Energy: "
                    f"{solution['energy_wh']:.2f} Wh"
                )

        if i % 10 == 0:

            print(
                f"Progress: {i}/"
                f"{len(candidate_waypoints)}"
            )

    return {
        "direct": direct_solution,
        "optimal": best_solution,
        "evaluated_routes": (
            len(candidate_waypoints) + 1
        ),
        "feasible_routes": feasible_routes
    }


# ============================================================
# 7. DISPLAY RESULTS
# ============================================================

def print_solution(title, solution):

    print(f"\n{title}")
    print("=" * 75)

    if solution is None:

        print("No feasible solution.")
        return

    print(f"Waypoints: {solution['waypoints']}")

    for i, segment in enumerate(
        solution["segments"],
        start=1
    ):

        print(f"\nSegment {i}")
        print("-" * 60)

        print(
            f"Distance: "
            f"{segment['distance']:.2f} m"
        )

        print(
            f"Heading: "
            f"{segment['heading']:.2f} deg"
        )

        print(
            f"Optimal speed: "
            f"{segment['speed']:.3f} m/s"
        )

        print(
            f"Maximum sampled wind: "
            f"{segment['maximum_wind']:.2f} m/s"
        )

        print(
            f"Maximum required thrust: "
            f"{segment['maximum_thrust']:.2f} N"
        )

        print(
            f"Average electrical power: "
            f"{segment['average_power']:.2f} W"
        )

        print(
            f"Duration: "
            f"{segment['duration'] / 60:.2f} min"
        )

        print(
            f"Energy: "
            f"{segment['energy_wh']:.2f} Wh"
        )

    print("\nTOTAL MISSION PERFORMANCE")
    print("-" * 60)

    print(
        f"Distance: "
        f"{solution['distance'] / 1000:.3f} km"
    )

    print(
        f"Duration: "
        f"{solution['duration'] / 60:.2f} min"
    )

    print(
        f"Total energy: "
        f"{solution['energy_wh']:.2f} Wh"
    )

    print(
        f"Final battery SOC: "
        f"{solution['soc']:.2f}%"
    )


# ============================================================
# 8. INDEPENDENT OPTIMIZATION EXPERIMENT
# ============================================================

if __name__ == "__main__":

    print("SAILWINT SPATIAL ROUTE OPTIMIZER")
    print("=" * 75)

    print(f"Start: {START}")
    print(f"Goal: {GOAL}")

    print(
        f"Mission deadline: "
        f"{MAX_DURATION / 60:.2f} min"
    )

    print(
        f"Waypoint resolution: "
        f"{WAYPOINT_STEP} m"
    )

    print(
        f"Speed resolution: "
        f"{SPEED_STEP} m/s"
    )

    print(
        f"Wind samples per segment: "
        f"{NUMBER_OF_SAMPLES}"
    )

    results = search_optimal_route()

    direct = results["direct"]
    optimal = results["optimal"]

    print_solution(
        "BASELINE: DIRECT ROUTE",
        direct
    )

    print_solution(
        "OPTIMIZED SPATIAL ROUTE",
        optimal
    )

    print("\nOPTIMIZATION PERFORMANCE")
    print("=" * 75)

    print(
        f"Evaluated routes: "
        f"{results['evaluated_routes']}"
    )

    print(
        f"Feasible routes: "
        f"{results['feasible_routes']}"
    )

    if direct is not None and optimal is not None:

        energy_saved = (
            direct["energy_wh"]
            - optimal["energy_wh"]
        )

        saving_percentage = (
            100 * energy_saved
            / direct["energy_wh"]
        )

        additional_distance = (
            optimal["distance"]
            - direct["distance"]
        )

        print(
            f"Energy saved: "
            f"{energy_saved:.2f} Wh"
        )

        print(
            f"Energy saving: "
            f"{saving_percentage:.2f}%"
        )

        print(
            f"Additional distance: "
            f"{additional_distance:.2f} m"
        )

        assert (
            optimal["energy_wh"]
            <= direct["energy_wh"] + 1e-8
        )

    if optimal is not None:

        assert (
            optimal["duration"]
            <= MAX_DURATION
        )

        assert (
            optimal["energy_wh"]
            <= BATTERY_CAPACITY
        )

        print("Mission constraint tests: PASSED")

    print("\nALL SPATIAL OPTIMIZATIONS COMPLETED")
