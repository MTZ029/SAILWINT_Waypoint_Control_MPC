
"""SAILWINT coarse-to-fine spatial route optimization."""

import time

import spatial_route_optimizer as optimizer


# ============================================================
# 1. REFINEMENT PARAMETERS
# ============================================================

REFINEMENT_STAGES = [
    {
        "name": "Local refinement",
        "radius": 500,
        "waypoint_step": 100,
        "speed_step": 0.025
    },
    {
        "name": "Fine refinement",
        "radius": 100,
        "waypoint_step": 25,
        "speed_step": 0.01
    }
]

# Higher sampling resolution for all refinement stages.
WIND_SAMPLES = 40


# ============================================================
# 2. GENERATE LOCAL WAYPOINTS
# ============================================================

def generate_local_waypoints(center, radius, step):

    waypoints = []

    cx, cy = center

    for dx in range(-radius, radius + 1, step):

        for dy in range(-radius, radius + 1, step):

            x = cx + dx
            y = cy + dy

            # Enforce geographical search boundaries.
            if not (0 <= x <= 4000):
                continue

            if not (0 <= y <= 3000):
                continue

            waypoint = (float(x), float(y))

            if waypoint in (
                optimizer.START,
                optimizer.GOAL
            ):
                continue

            waypoints.append(waypoint)

    return waypoints


# ============================================================
# 3. REFINE THE CURRENT BEST ROUTE
# ============================================================

def refine_route(previous_solution, stage):

    optimizer.SPEED_STEP = stage["speed_step"]

    if len(previous_solution["waypoints"]) == 3:

        center = previous_solution["waypoints"][1]

    else:

        center = (
            (optimizer.START[0] + optimizer.GOAL[0]) / 2,
            (optimizer.START[1] + optimizer.GOAL[1]) / 2
        )

    candidates = generate_local_waypoints(
        center,
        stage["radius"],
        stage["waypoint_step"]
    )

    # Re-evaluate the previous route at the new resolution.
    best = optimizer.optimize_spatial_route(
        previous_solution["waypoints"]
    )

    direct = optimizer.optimize_spatial_route(
        [optimizer.START, optimizer.GOAL]
    )

    if direct is not None:

        if best is None or direct["energy_wh"] < best["energy_wh"]:

            best = direct

    print(f"\n{stage['name'].upper()}")
    print("=" * 75)

    print(f"Search centre: {center}")
    print(f"Search radius: {stage['radius']} m")
    print(f"Waypoint spacing: {stage['waypoint_step']} m")
    print(f"Speed resolution: {stage['speed_step']} m/s")
    print(f"Candidate waypoints: {len(candidates)}")

    start_time = time.perf_counter()

    feasible_routes = 0

    for i, waypoint in enumerate(candidates, start=1):

        solution = optimizer.optimize_spatial_route(
            [
                optimizer.START,
                waypoint,
                optimizer.GOAL
            ]
        )

        if solution is not None:

            feasible_routes += 1

            if (
                best is None
                or solution["energy_wh"] < best["energy_wh"]
            ):

                best = solution

                print(
                    f"New best | "
                    f"Waypoint: {waypoint} | "
                    f"Energy: {best['energy_wh']:.4f} Wh"
                )

        if i % 20 == 0:

            print(
                f"Progress: {i}/{len(candidates)}"
            )

    elapsed = time.perf_counter() - start_time

    print(f"\nFeasible local routes: {feasible_routes}")
    print(f"Search computation time: {elapsed:.3f} s")

    return best


# ============================================================
# 4. DISPLAY CONVERGENCE RESULTS
# ============================================================

def print_summary(name, solution):

    if solution is None:

        print(f"{name}: No feasible solution")
        return

    if len(solution["waypoints"]) == 3:

        waypoint = solution["waypoints"][1]

    else:

        waypoint = "Direct route"

    speeds = [
        segment["speed"]
        for segment in solution["segments"]
    ]

    print(f"\n{name}")
    print("-" * 75)

    print(f"Waypoint: {waypoint}")
    print(f"Velocities: {speeds}")

    print(
        f"Distance: "
        f"{solution['distance']:.3f} m"
    )

    print(
        f"Duration: "
        f"{solution['duration'] / 60:.4f} min"
    )

    print(
        f"Energy: "
        f"{solution['energy_wh']:.4f} Wh"
    )

    print(
        f"Final SOC: "
        f"{solution['soc']:.4f}%"
    )


# ============================================================
# 5. MAIN EXPERIMENT
# ============================================================

if __name__ == "__main__":

    print("SAILWINT ROUTE REFINEMENT")
    print("=" * 75)

    # Recompute the coarse solution using the same wind
    # sampling resolution as the refinement stages.

    optimizer.NUMBER_OF_SAMPLES = WIND_SAMPLES
    optimizer.WAYPOINT_STEP = 500
    optimizer.SPEED_STEP = 0.05

    print(f"Wind samples per segment: {WIND_SAMPLES}")

    start_time = time.perf_counter()

    coarse_results = optimizer.search_optimal_route()

    coarse = coarse_results["optimal"]

    if coarse is None:

        raise RuntimeError("No feasible coarse route")

    coarse_time = time.perf_counter() - start_time

    print(f"\nCoarse search time: {coarse_time:.3f} s")

    solutions = [("Coarse solution", coarse)]

    current = coarse

    for stage in REFINEMENT_STAGES:

        current = refine_route(current, stage)

        if current is None:

            raise RuntimeError("Refinement failed")

        solutions.append(
            (stage["name"], current)
        )

    print("\nCONVERGENCE COMPARISON")
    print("=" * 75)

    for name, solution in solutions:

        print_summary(name, solution)

    final = solutions[-1][1]

    energy_saved = (
        coarse["energy_wh"] - final["energy_wh"]
    )

    improvement = (
        100 * energy_saved / coarse["energy_wh"]
    )

    print("\nREFINEMENT PERFORMANCE")
    print("=" * 75)

    print(
        f"Additional energy saved: "
        f"{energy_saved:.4f} Wh"
    )

    print(
        f"Additional improvement: "
        f"{improvement:.4f}%"
    )

    assert final["duration"] <= optimizer.MAX_DURATION

    assert final["energy_wh"] <= optimizer.BATTERY_CAPACITY

    print("Mission constraint tests: PASSED")

    # ========================================================
    # 6. WIND SAMPLING CONVERGENCE TEST
    # ========================================================

    print("\nWIND SAMPLING CONVERGENCE")
    print("=" * 75)

    for number_of_samples in [10, 20, 40, 80, 160]:

        total_energy = 0.0
        feasible = True

        for i, segment in enumerate(final["segments"]):

            start = final["waypoints"][i]
            end = final["waypoints"][i + 1]

            geometry = optimizer.calculate_segment(
                start,
                end
            )

            samples = optimizer.sample_segment_wind(
                start,
                end,
                number_of_samples=number_of_samples
            )

            result = optimizer.evaluate_spatial_segment(
                geometry,
                samples,
                segment["speed"]
            )

            if result is None:

                feasible = False
                break

            total_energy += result["energy_wh"]

        if feasible:

            print(
                f"Samples: {number_of_samples:3d} | "
                f"Energy: {total_energy:.6f} Wh"
            )

        else:

            print(
                f"Samples: {number_of_samples:3d} | "
                f"Infeasible"
            )

    print("\nALL ROUTE REFINEMENT TESTS COMPLETED")
