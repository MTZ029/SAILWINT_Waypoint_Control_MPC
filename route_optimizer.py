
"""SAILWINT multi-segment energy-aware route optimizer."""

import math
from itertools import product

from speed_optimizer import evaluate_candidate
from energy_model import BATTERY_CAPACITY


# ============================================================
# 1. MISSION PARAMETERS
# ============================================================

MIN_SPEED = 0.3
MAX_SPEED = 3.0
SPEED_STEP = 0.01

MAX_DURATION = 7200.0

WIND_SPEED = 8.0
WIND_DIRECTION = 90.0

START = (0.0, 0.0)
GOAL = (4000.0, 3000.0)

ROUTES = {
    "Direct": [
        START,
        GOAL
    ],

    "North-first": [
        START,
        (0.0, 3000.0),
        GOAL
    ],

    "East-first": [
        START,
        (4000.0, 0.0),
        GOAL
    ]
}


# ============================================================
# 2. ROUTE GEOMETRY
# ============================================================

def calculate_segment(start, end):
    """Calculate distance and maritime heading."""

    dx = end[0] - start[0]
    dy = end[1] - start[1]

    distance = math.hypot(dx, dy)

    if distance <= 0:
        raise ValueError("Zero-length route segment")

    heading = (
        math.degrees(math.atan2(dx, dy))
        % 360
    )

    return {
        "start": start,
        "end": end,
        "distance": distance,
        "heading": heading
    }


def calculate_route_segments(waypoints):
    """Convert route waypoints into segments."""

    if len(waypoints) < 2:
        raise ValueError("Route needs two waypoints")

    segments = []

    for i in range(len(waypoints) - 1):

        segment = calculate_segment(
            waypoints[i],
            waypoints[i + 1]
        )

        segments.append(segment)

    return segments


# ============================================================
# 3. GENERATE FEASIBLE SEGMENT SPEEDS
# ============================================================

def generate_segment_candidates(
    segment,
    wind_speed,
    wind_direction,
    max_duration
):
    """Precompute energy and time for each speed."""

    candidates = []

    steps = round(
        (MAX_SPEED - MIN_SPEED) / SPEED_STEP
    )

    for i in range(steps + 1):

        speed = round(
            MIN_SPEED + i * SPEED_STEP,
            6
        )

        result = evaluate_candidate(
            speed,
            segment["heading"],
            wind_speed,
            wind_direction,
            segment["distance"],
            max_duration
        )

        if result["feasible"]:

            candidates.append(result)

    return candidates


# ============================================================
# 4. JOINT ROUTE AND SPEED EVALUATION
# ============================================================

def optimize_route(
    waypoints,
    wind_speed,
    wind_direction,
    max_duration=MAX_DURATION
):
    """Optimize segment speeds under global constraints."""

    segments = calculate_route_segments(
        waypoints
    )

    candidate_lists = []

    for segment in segments:

        candidates = generate_segment_candidates(
            segment,
            wind_speed,
            wind_direction,
            max_duration
        )

        if not candidates:
            return None

        candidate_lists.append(candidates)

    best_solution = None

    evaluated_combinations = 0
    feasible_combinations = 0

    # Jointly evaluate segment speed combinations
    for combination in product(*candidate_lists):

        evaluated_combinations += 1

        total_duration = sum(
            item["duration"]
            for item in combination
        )

        # Global mission deadline
        if total_duration > max_duration:
            continue

        total_energy = sum(
            item["energy_wh"]
            for item in combination
        )

        # Global battery constraint
        if total_energy > BATTERY_CAPACITY:
            continue

        feasible_combinations += 1

        if (
            best_solution is None
            or total_energy
            < best_solution["energy_wh"]
        ):

            total_distance = sum(
                segment["distance"]
                for segment in segments
            )

            best_solution = {
                "segments": segments,
                "segment_solutions": combination,
                "distance": total_distance,
                "duration": total_duration,
                "energy_wh": total_energy,
                "soc": (
                    100
                    * (
                        1
                        - total_energy
                        / BATTERY_CAPACITY
                    )
                )
            }

    if best_solution is not None:

        best_solution["evaluated_combinations"] = (
            evaluated_combinations
        )

        best_solution["feasible_combinations"] = (
            feasible_combinations
        )

    return best_solution


# ============================================================
# 5. DISPLAY ROUTE RESULTS
# ============================================================

def print_route_solution(name, solution):

    print(f"\nROUTE: {name}")
    print("-" * 75)

    if solution is None:

        print("No feasible route solution.")
        return

    for i, (segment, result) in enumerate(
        zip(
            solution["segments"],
            solution["segment_solutions"]
        ),
        start=1
    ):

        print(f"\nSegment {i}")

        print(
            f"  Distance: "
            f"{segment['distance']:.2f} m"
        )

        print(
            f"  Heading: "
            f"{segment['heading']:.2f} deg"
        )

        print(
            f"  Optimal speed: "
            f"{result['speed']:.3f} m/s"
        )

        print(
            f"  Required thrust: "
            f"{result['thrust']:.2f} N"
        )

        print(
            f"  Duration: "
            f"{result['duration'] / 60:.2f} min"
        )

        print(
            f"  Energy: "
            f"{result['energy_wh']:.2f} Wh"
        )

    print("\nTOTAL ROUTE PERFORMANCE")
    print("-" * 75)

    print(
        f"Distance: "
        f"{solution['distance'] / 1000:.2f} km"
    )

    print(
        f"Duration: "
        f"{solution['duration'] / 60:.2f} min"
    )

    print(
        f"Energy: "
        f"{solution['energy_wh']:.2f} Wh"
    )

    print(
        f"Final SOC: "
        f"{solution['soc']:.2f}%"
    )

    print(
        f"Evaluated combinations: "
        f"{solution['evaluated_combinations']}"
    )

    print(
        f"Feasible combinations: "
        f"{solution['feasible_combinations']}"
    )


# ============================================================
# 6. ROUTE OPTIMIZATION EXPERIMENT
# ============================================================

if __name__ == "__main__":

    print("SAILWINT ENERGY-AWARE ROUTE OPTIMIZATION")
    print("=" * 75)

    print(f"Start: {START}")
    print(f"Goal: {GOAL}")

    print(f"Wind speed: {WIND_SPEED} m/s")
    print(f"Wind from: {WIND_DIRECTION} deg")

    print(
        f"Mission deadline: "
        f"{MAX_DURATION / 60:.2f} min"
    )

    route_results = {}

    for name, waypoints in ROUTES.items():

        solution = optimize_route(
            waypoints,
            WIND_SPEED,
            WIND_DIRECTION
        )

        print_route_solution(
            name,
            solution
        )

        if solution is not None:

            route_results[name] = solution

    print("\n" + "=" * 75)
    print("FINAL ROUTE COMPARISON")
    print("=" * 75)

    for name, result in route_results.items():

        print(
            f"{name:15s} | "
            f"Distance: "
            f"{result['distance'] / 1000:5.2f} km | "
            f"Time: "
            f"{result['duration'] / 60:6.2f} min | "
            f"Energy: "
            f"{result['energy_wh']:7.2f} Wh"
        )

    if route_results:

        best_route_name = min(
            route_results,
            key=lambda name:
                route_results[name]["energy_wh"]
        )

        best_route = route_results[
            best_route_name
        ]

        print("\nOPTIMAL ROUTE")
        print("-" * 75)

        print(f"Selected route: {best_route_name}")

        print(
            f"Minimum energy: "
            f"{best_route['energy_wh']:.2f} Wh"
        )

        print(
            f"Journey duration: "
            f"{best_route['duration'] / 60:.2f} min"
        )

        print(
            f"Remaining SOC: "
            f"{best_route['soc']:.2f}%"
        )

    else:

        print("No feasible mission route found.")

    print("\nALL ROUTE OPTIMIZATIONS COMPLETED")
    