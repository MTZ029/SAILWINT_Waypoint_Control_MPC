
"""SAILWINT simplified hydrodynamic resistance model."""

from wind_model import (
    calculate_apparent_wind,
    calculate_aerodynamic_force
)


# ============================================================
# 1. HYDRODYNAMIC RESISTANCE
# ============================================================

def calculate_water_resistance(
    boat_speed,
    resistance_coefficient=25.0
):
    """Calculate quadratic longitudinal water resistance.

    boat_speed: velocity relative to water (m/s)
    resistance_coefficient: kg/m
    returns: signed force in Newtons
    """

    if resistance_coefficient < 0:
        raise ValueError(
            "Resistance coefficient cannot be negative"
        )

    water_force = (
        -resistance_coefficient
        * boat_speed
        * abs(boat_speed)
    )

    return water_force


# ============================================================
# 2. STEADY-STATE PROPULSION REQUIREMENTS
# ============================================================

def calculate_propulsion_requirement(
    boat_speed,
    aerodynamic_surge_force,
    resistance_coefficient=25.0
):
    """Calculate thrust and useful power at constant speed.

    Assumptions:
        Forward vessel motion
        Zero water current
        No active braking or regeneration
        No acceleration
    """

    if boat_speed < 0:
        raise ValueError(
            "Propulsion model assumes forward motion"
        )

    water_force = calculate_water_resistance(
        boat_speed,
        resistance_coefficient
    )

    # Force balance at constant velocity
    required_thrust = (
        -aerodynamic_surge_force
        -water_force
    )

    # Forward motor thrust cannot be negative
    motor_thrust = max(0.0, required_thrust)

    # Useful propulsive power
    mechanical_power = motor_thrust * boat_speed

    return {
        "water_force": water_force,
        "aerodynamic_surge": aerodynamic_surge_force,
        "required_thrust": required_thrust,
        "motor_thrust": motor_thrust,
        "mechanical_power": mechanical_power,
        "braking_required": required_thrust < 0
    }


# ============================================================
# 3. INDEPENDENT MODEL TESTING
# ============================================================

if __name__ == "__main__":

    print("SAILWINT HYDRODYNAMIC MODEL")
    print("=" * 60)

    print("\nTEST 1: WATER RESISTANCE")
    print("-" * 60)

    for speed in [-2, 0, 1, 2, 3, 4]:

        force = calculate_water_resistance(speed)

        print(
            f"Speed: {speed:5.1f} m/s | "
            f"Water force: {force:8.2f} N"
        )

    print("\nTEST 2: COMBINED WIND AND WATER FORCES")
    print("-" * 60)

    scenarios = [
        ("Headwind", 8, 90, 2, 90),
        ("Crosswind", 8, 90, 2, 0),
        ("Tailwind", 8, 90, 2, 270),
        ("No true wind", 0, 90, 2, 270)
    ]

    for name, vw, tw, vb, psi in scenarios:

        apparent = calculate_apparent_wind(
            vw, tw, vb, psi
        )

        aerodynamic = calculate_aerodynamic_force(
            apparent["apparent_speed"],
            apparent["relative_angle"]
        )

        propulsion = calculate_propulsion_requirement(
            vb,
            aerodynamic["surge_force"]
        )

        print(f"\n{name}")
        print("-" * 40)

        print(
            f"Apparent wind: "
            f"{apparent['apparent_speed']:.2f} m/s"
        )

        print(
            f"Aerodynamic surge: "
            f"{propulsion['aerodynamic_surge']:.2f} N"
        )

        print(
            f"Water resistance: "
            f"{propulsion['water_force']:.2f} N"
        )

        print(
            f"Required thrust: "
            f"{propulsion['required_thrust']:.2f} N"
        )

        print(
            f"Motor thrust: "
            f"{propulsion['motor_thrust']:.2f} N"
        )

        print(
            f"Mechanical power: "
            f"{propulsion['mechanical_power']:.2f} W"
        )

        print(
            f"Braking required: "
            f"{propulsion['braking_required']}"
        )

    print("\nALL HYDRODYNAMIC TESTS COMPLETED")
