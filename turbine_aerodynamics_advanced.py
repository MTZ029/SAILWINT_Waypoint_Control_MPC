"""Exact shared turbine computations. Simulation only."""

from turbine_aerodynamics import (
    calculate_turbine_aerodynamics,
    TURBINE_1_POSITION,
    TURBINE_2_POSITION,
)
from sailwint_parameters_v2 import PARAMETERS


def apply_mounting_position(result, position):
    """Reuse aerodynamic forces and calculate mounting moment."""
    x, y = map(float, position)

    fx = result["surge_force_n"]
    fy = result["sway_force_n"]

    return dict(
        result,
        yaw_moment_nm=x * fy - y * fx,
    )


def calculate_shared_rotor_options(
    apparent_wind_speed,
    relative_wind_angle,
    yaw_offsets=(-60, -30, 0, 30, 60),
    parameters=PARAMETERS,
):
    """Calculate identical rotor aerodynamics only once."""

    left_rotors = []
    right_rotors = []

    for offset in yaw_offsets:

        rotor_angle = relative_wind_angle + offset

        shared = calculate_turbine_aerodynamics(
            apparent_wind_speed,
            relative_wind_angle,
            rotor_angle,
            TURBINE_1_POSITION,
            parameters,
        )

        left_rotors.append(shared)

        right_rotors.append(
            apply_mounting_position(
                shared,
                TURBINE_2_POSITION,
            )
        )

    return left_rotors, right_rotors
