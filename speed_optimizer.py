
"""SAILWINT steady-state energy-optimal speed selection."""

from wind_model import (
    calculate_apparent_wind,
    calculate_aerodynamic_force
)

from hydrodynamic_model import (
    calculate_propulsion_requirement
)

from energy_model import (
    calculate_electrical_power,
    BATTERY_CAPACITY
)

from speed_controller import MAX_THRUST


# ============================================================
# 1. OPTIMIZATION PARAMETERS
# ============================================================

MIN_SPEED = 0.3          # m/s
MAX_SPEED = 3.0          # m/s
SPEED_STEP = 0.001       # m/s

DISTANCE = 5000.0        # metres
MAX_DURATION = 7200.0    # seconds

REFERENCE_SPEED = 2.0    # m/s


# ============================================================
# 2. OBJECTIVE FUNCTION
# ============================================================

def evaluate_candidate(
    boat_speed,
    boat_heading,
    wind_speed,
    wind_direction,
    distance=DISTANCE,
    max_duration=MAX_DURATION
):
    """Evaluate energy and constraints for a candidate speed."""

    if boat_speed <= 0:
        raise ValueError("Speed must be positive")

    if distance <= 0 or max_duration <= 0:
        raise ValueError("Invalid mission parameters")

    # Apparent wind
    apparent = calculate_apparent_wind(
        wind_speed,
        wind_direction,
        boat_speed,
        boat_heading
    )

    # Aerodynamic forces
    aerodynamic = calculate_aerodynamic_force(
        apparent["apparent_speed"],
        apparent["relative_angle"]
    )

    # Steady-state thrust requirement
    propulsion = calculate_propulsion_requirement(
        boat_speed,
        aerodynamic["surge_force"]
    )

    required_thrust = propulsion["required_thrust"]

    # Electrical power
    power = calculate_electrical_power(
        propulsion["motor_thrust"],
        boat_speed
    )

    electrical_power = power["electrical_power"]

    # Mission duration
    duration = distance / boat_speed

    # Objective function: total energy in Wh
    energy = (
        electrical_power * duration / 3600.0
    )

    # Check optimization constraints
    violations = []

    if not MIN_SPEED <= boat_speed <= MAX_SPEED:
        violations.append("Speed limit")

    if required_thrust < 0:
        violations.append("Active braking required")

    if required_thrust > MAX_THRUST:
        violations.append("Maximum thrust exceeded")

    if duration > max_duration:
        violations.append("Mission deadline exceeded")

    if energy > BATTERY_CAPACITY:
        violations.append("Insufficient battery energy")

    feasible = len(violations) == 0

    return {
        "speed": boat_speed,
        "thrust": required_thrust,
        "electrical_power": electrical_power,
        "duration": duration,
        "energy_wh": energy,
        "energy_per_km": energy / (distance / 1000),
        "soc": max(
            0.0,
            100 * (1 - energy / BATTERY_CAPACITY)
        ),
        "feasible": feasible,
        "violations": violations
    }


# ============================================================
# 3. GRID SEARCH OPTIMIZER
# ============================================================

def optimize_speed(
    boat_heading,
    wind_speed,
    wind_direction,
    distance=DISTANCE,
    max_duration=MAX_DURATION
):
    """Find the minimum-energy feasible vessel speed."""

    best_solution = None

    feasible_count = 0

    number_of_steps = round(
        (MAX_SPEED - MIN_SPEED) / SPEED_STEP
    )

    for i in range(number_of_steps + 1):

        candidate_speed = round(
            MIN_SPEED + i * SPEED_STEP,
            6
        )

        candidate = evaluate_candidate(
            candidate_speed,
            boat_heading,
            wind_speed,
            wind_direction,
            distance,
            max_duration
        )

        # Reject infeasible solutions
        if not candidate["feasible"]:
            continue

        feasible_count += 1

        # Update the best solution
        if (
            best_solution is None
            or candidate["energy_wh"]
            < best_solution["energy_wh"]
        ):
            best_solution = candidate

    return {
        "optimal_solution": best_solution,
        "evaluated_candidates": number_of_steps + 1,
        "feasible_candidates": feasible_count
    }


# ============================================================
# 4. DISPLAY RESULTS
# ============================================================

def print_solution(title, solution):

    print(f"\n{title}")
    print("-" * 60)

    if solution is None:
        print("No feasible solution found.")
        return

    print(
        f"Velocity: "
        f"{solution['speed']:.3f} m/s"
    )

    print(
        f"Required thrust: "
        f"{solution['thrust']:.2f} N"
    )

    print(
        f"Electrical power: "
        f"{solution['electrical_power']:.2f} W"
    )

    print(
        f"Journey duration: "
        f"{solution['duration'] / 60:.2f} min"
    )

    print(
        f"Total energy: "
        f"{solution['energy_wh']:.2f} Wh"
    )

    print(
        f"Energy per kilometre: "
        f"{solution['energy_per_km']:.2f} Wh/km"
    )

    print(
        f"Final battery SOC: "
        f"{solution['soc']:.2f}%"
    )

    print(
        f"Feasible: "
        f"{solution['feasible']}"
    )

    if solution["violations"]:
        print(
            "Constraint violations: "
            + ", ".join(solution["violations"])
        )


# ============================================================
# 5. INDEPENDENT OPTIMIZATION TESTS
# ============================================================

if __name__ == "__main__":

    print("SAILWINT ENERGY-OPTIMAL SPEED SELECTION")
    print("=" * 75)

    print(f"Mission distance: {DISTANCE / 1000} km")

    print(
        f"Maximum mission duration: "
        f"{MAX_DURATION / 60} min"
    )

    print(f"Battery capacity: {BATTERY_CAPACITY} Wh")
    print(f"Maximum thrust: {MAX_THRUST} N")

    scenarios = [
        ("Headwind", 8, 90, 90),
        ("Crosswind", 8, 90, 0),
        ("Tailwind", 8, 90, 270),
        ("No true wind", 0, 90, 270)
    ]

    for name, vw, tw, psi in scenarios:

        print(f"\nSCENARIO: {name}")
        print("=" * 75)

        # Original fixed-speed solution
        baseline = evaluate_candidate(
            REFERENCE_SPEED,
            psi,
            vw,
            tw
        )

        # Energy-optimal solution
        optimization = optimize_speed(
            psi,
            vw,
            tw
        )

        optimal = optimization["optimal_solution"]

        print_solution(
            "BASELINE: FIXED SPEED",
            baseline
        )

        print_solution(
            "OPTIMIZED SPEED",
            optimal
        )

        print("\nOPTIMIZATION PERFORMANCE")
        print("-" * 60)

        print(
            f"Evaluated candidates: "
            f"{optimization['evaluated_candidates']}"
        )

        print(
            f"Feasible candidates: "
            f"{optimization['feasible_candidates']}"
        )

        if optimal is not None and baseline["feasible"]:

            energy_saved = (
                baseline["energy_wh"]
                - optimal["energy_wh"]
            )

            saving_percentage = (
                energy_saved
                / baseline["energy_wh"]
                * 100
            )

            extra_time = (
                optimal["duration"]
                - baseline["duration"]
            ) / 60

            print(
                f"Energy saved: "
                f"{energy_saved:.2f} Wh"
            )

            print(
                f"Energy saving: "
                f"{saving_percentage:.2f}%"
            )

            print(
                f"Additional journey time: "
                f"{extra_time:.2f} min"
            )

        print("=" * 75)

    print("\nALL SPEED OPTIMIZATIONS COMPLETED")


    