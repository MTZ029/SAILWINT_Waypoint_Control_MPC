
"""SAILWINT simplified longitudinal vessel dynamics."""

import math

from wind_model import (
    calculate_apparent_wind,
    calculate_aerodynamic_force
)

from hydrodynamic_model import (
    calculate_water_resistance
)


# ============================================================
# 1. SIMULATION PARAMETERS
# ============================================================

VESSEL_MASS = 100.0
RESISTANCE_COEFFICIENT = 25.0

DT = 0.1
SIMULATION_TIME = 60.0

MOTOR_THRUST = 100.0


# ============================================================
# 2. VESSEL DYNAMIC MODEL
# ============================================================

def calculate_vessel_dynamics(
    boat_speed,
    boat_heading,
    motor_thrust,
    wind_speed,
    wind_direction,
    vessel_mass=VESSEL_MASS,
    resistance_coefficient=RESISTANCE_COEFFICIENT
):
    """Calculate longitudinal vessel acceleration."""

    if vessel_mass <= 0:
        raise ValueError("Vessel mass must be positive")

    # Signed vessel velocity converted into speed and course
    motion_heading = (
        boat_heading if boat_speed >= 0
        else (boat_heading + 180) % 360
    )

    # Apparent wind
    apparent = calculate_apparent_wind(
        wind_speed,
        wind_direction,
        abs(boat_speed),
        motion_heading
    )

    # Wind angle relative to the vessel bow
    if apparent["apparent_direction"] is None:
        relative_angle = None
    else:
        relative_angle = (
            (apparent["apparent_direction"]
             - boat_heading + 180) % 360
        ) - 180

    # Aerodynamic forces
    aerodynamic = calculate_aerodynamic_force(
        apparent["apparent_speed"],
        relative_angle
    )

    air_force = aerodynamic["surge_force"]

    # Hydrodynamic resistance
    water_force = calculate_water_resistance(
        boat_speed,
        resistance_coefficient
    )

    # Newton's second law
    net_force = (
        motor_thrust
        + air_force
        + water_force
    )

    acceleration = net_force / vessel_mass

    return {
        "air_force": air_force,
        "water_force": water_force,
        "net_force": net_force,
        "acceleration": acceleration
    }


# ============================================================
# 3. NUMERICAL INTEGRATION
# ============================================================

def update_velocity(
    current_velocity,
    acceleration,
    dt=DT
):
    """Forward Euler integration."""

    if dt <= 0:
        raise ValueError("Time step must be positive")

    next_velocity = (
        current_velocity
        + acceleration * dt
    )

    return next_velocity


# ============================================================
# 4. INDEPENDENT DYNAMIC SIMULATION
# ============================================================

if __name__ == "__main__":

    print("SAILWINT DYNAMIC VESSEL MODEL")
    print("=" * 70)

    scenarios = [
        ("Headwind", 8, 90, 90),
        ("Crosswind", 8, 90, 0),
        ("Tailwind", 8, 90, 270),
        ("No true wind", 0, 90, 270)
    ]

    steps = round(SIMULATION_TIME / DT)

    for name, vw, tw, psi in scenarios:

        velocity = 0.0

        print(f"\nSCENARIO: {name}")
        print("-" * 70)

        for step in range(steps + 1):

            simulation_time = step * DT

            dynamics = calculate_vessel_dynamics(
                velocity,
                psi,
                MOTOR_THRUST,
                vw,
                tw
            )

            # Print every five simulated seconds
            if step % round(5 / DT) == 0:

                print(
                    f"Time: {simulation_time:5.1f} s | "
                    f"Speed: {velocity:6.3f} m/s | "
                    f"Accel: "
                    f"{dynamics['acceleration']:7.4f} m/s2 | "
                    f"Net force: "
                    f"{dynamics['net_force']:7.3f} N"
                )

            if step < steps:

                velocity = update_velocity(
                    velocity,
                    dynamics["acceleration"],
                    DT
                )

        print("-" * 70)

        print(
            f"Final velocity: "
            f"{velocity:.3f} m/s"
        )

        print(
            f"Final acceleration: "
            f"{dynamics['acceleration']:.6f} m/s2"
        )

        print(
            f"Final net force: "
            f"{dynamics['net_force']:.6f} N"
        )

        print("=" * 70)

    print("\nALL DYNAMIC SIMULATIONS COMPLETED")
