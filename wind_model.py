"""SAILWINT wind-vessel interaction model."""

import math


# ============================================================
# 1. APPARENT WIND MODEL
# ============================================================

def calculate_apparent_wind(
    wind_speed,
    wind_direction,
    boat_speed,
    boat_heading
):
    """Calculate apparent wind in North-East coordinates.

    Speeds: m/s
    Angles: degrees clockwise from North
    Wind directions use the wind-from convention.
    """

    theta = math.radians(wind_direction)
    psi = math.radians(boat_heading)

    # True wind velocity
    wind_north = -wind_speed * math.cos(theta)
    wind_east = -wind_speed * math.sin(theta)

    # Vessel velocity
    boat_north = boat_speed * math.cos(psi)
    boat_east = boat_speed * math.sin(psi)

    # Apparent wind velocity
    apparent_north = wind_north - boat_north
    apparent_east = wind_east - boat_east

    # Apparent wind magnitude
    apparent_speed = math.hypot(
        apparent_north,
        apparent_east
    )

    # Direction is undefined for zero apparent wind
    if apparent_speed < 1e-9:
        apparent_direction = None
        relative_angle = None

    else:
        apparent_direction = math.degrees(
            math.atan2(
                -apparent_east,
                -apparent_north
            )
        ) % 360

        relative_angle = (
            (apparent_direction - boat_heading + 180)
            % 360
        ) - 180

    return {
        "apparent_speed": apparent_speed,
        "apparent_direction": apparent_direction,
        "relative_angle": relative_angle,
        "north": apparent_north,
        "east": apparent_east
    }


# ============================================================
# 2. AERODYNAMIC FORCE MODEL
# ============================================================

def calculate_aerodynamic_force(
    apparent_speed,
    relative_angle,
    air_density=1.225,
    drag_coefficient=1.0,
    reference_area=1.0
):
    """Calculate simplified aerodynamic forces.

    Body coordinates:
        x: forward
        y: starboard

    Speed: m/s
    Angle: degrees, wind-from convention
    Force: Newtons
    """

    if apparent_speed < 0:
        raise ValueError("Wind speed cannot be negative")

    # Zero apparent wind produces zero aerodynamic force
    if apparent_speed < 1e-9:
        return {
            "total_force": 0.0,
            "surge_force": 0.0,
            "sway_force": 0.0
        }

    if relative_angle is None:
        raise ValueError("Wind direction is undefined")

    beta = math.radians(relative_angle)

    # Total aerodynamic drag force
    total_force = (
        0.5
        * air_density
        * drag_coefficient
        * reference_area
        * apparent_speed**2
    )

    # Force decomposition in vessel body coordinates
    surge_force = -total_force * math.cos(beta)
    sway_force = -total_force * math.sin(beta)

    return {
        "total_force": total_force,
        "surge_force": surge_force,
        "sway_force": sway_force
    }


# ============================================================
# 3. INDEPENDENT MODEL TESTING
# ============================================================

if __name__ == "__main__":

    scenarios = [
        ("Stationary", 8, 90, 0, 270),
        ("Headwind", 8, 90, 2, 90),
        ("Tailwind", 8, 90, 2, 270),
        ("Crosswind", 8, 90, 2, 0),
        ("No true wind", 0, 90, 2, 270),
        ("Zero apparent wind", 8, 90, 8, 270)
    ]

    print("SAILWINT WIND-VESSEL INTERACTION MODEL")
    print("=" * 60)

    for name, vw, tw, vb, psi in scenarios:

        # Calculate apparent wind
        result = calculate_apparent_wind(
            vw, tw, vb, psi
        )

        print(f"\n{name}")
        print("-" * 40)

        print("Apparent wind:")

        for key, value in result.items():
            if value is None:
                print(f"{key}: undefined")
            else:
                print(f"{key}: {value:.2f}")

        # Calculate aerodynamic forces
        forces = calculate_aerodynamic_force(
            result["apparent_speed"],
            result["relative_angle"]
        )

        print("\nAerodynamic forces:")

        for key, value in forces.items():
            print(f"{key}: {value:.2f} N")

        print("=" * 60)

    print("\nALL SIX TEST SCENARIOS COMPLETED")