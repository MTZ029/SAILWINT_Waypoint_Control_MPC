"""
SAILWINT turbine aerodynamic force model.

Body frame:
    +x = forward
    +y = starboard
    +Mz = clockwise yaw

All turbine force coefficients and mounting
coordinates are provisional.

Simulation only.
"""

import math

from sailwint_parameters import PARAMETERS
from wind_model import calculate_apparent_wind
from wind_turbine_model import calculate_turbine_power


# Provisional engineering assumptions
ACTIVE_CT = 0.60
INACTIVE_CT = 0.10

# Turbine mounting coordinates relative to CG [m]
TURBINE_1_POSITION = (0.5, -0.75)
TURBINE_2_POSITION = (0.5, 0.75)


def wrap_angle(angle):
    return (angle + 180.0) % 360.0 - 180.0


def calculate_turbine_aerodynamics(
    apparent_wind_speed,
    relative_wind_angle,
    rotor_angle_deg,
    position=(0.0, 0.0),
    parameters=PARAMETERS,
):

    v = float(apparent_wind_speed)
    beta = float(relative_wind_angle)
    rotor = float(rotor_angle_deg)
    x, y = map(float, position)

    if not all(
        math.isfinite(value)
        for value in (v, beta, rotor, x, y)
    ):
        raise ValueError("Non-finite aerodynamic input")

    if v < 0:
        raise ValueError("Negative wind speed")

    yaw_error = wrap_angle(beta - rotor)

    generation = calculate_turbine_power(
        v,
        yaw_error,
        parameters,
    )

    active = generation["operating_mode"] in (
        "PARTIAL_LOAD",
        "RATED",
    )

    ct = ACTIVE_CT if active else INACTIVE_CT

    # Active rotor axial loading.
    # Inactive rotor uses simplified residual drag.
    dynamic_pressure = (
        0.5 * parameters.air_density * v**2
    )

    if active:

        cosine = max(
            0.0,
            math.cos(math.radians(yaw_error)),
        )

        force = (
            dynamic_pressure
            * parameters.rotor_area_m2
            * ct
            * cosine**2
        )

        force_angle = math.radians(rotor)

    else:

        force = (
            dynamic_pressure
            * parameters.rotor_area_m2
            * ct
        )

        force_angle = math.radians(beta)

    # Reaction force acts away from inflow
    fx = -force * math.cos(force_angle)
    fy = -force * math.sin(force_angle)

    # Moment about vessel centre of gravity
    mz = x * fy - y * fx

    return {
        "yaw_error_deg": yaw_error,
        "rotor_angle_deg": rotor,
        "thrust_coefficient": ct,
        "aerodynamic_force_n": force,
        "surge_force_n": fx,
        "sway_force_n": fy,
        "yaw_moment_nm": mz,
        "electrical_power_w": (
            generation["electrical_power_w"]
        ),
        "operating_mode": (
            generation["operating_mode"]
        ),
    }


def calculate_vessel_turbines(
    wind_speed,
    wind_direction,
    boat_speed,
    boat_heading,
    rotor_angle_1=None,
    rotor_angle_2=None,
    parameters=PARAMETERS,
):

    apparent = calculate_apparent_wind(
        wind_speed,
        wind_direction,
        boat_speed,
        boat_heading,
    )

    v = apparent["apparent_speed"]
    beta = apparent["relative_angle"]

    if beta is None:
        beta = 0.0

    # None represents ideal instantaneous alignment.
    # This is NOT a physical yaw actuator model.
    if rotor_angle_1 is None:
        rotor_angle_1 = beta

    if rotor_angle_2 is None:
        rotor_angle_2 = beta

    t1 = calculate_turbine_aerodynamics(
        v,
        beta,
        rotor_angle_1,
        TURBINE_1_POSITION,
        parameters,
    )

    t2 = calculate_turbine_aerodynamics(
        v,
        beta,
        rotor_angle_2,
        TURBINE_2_POSITION,
        parameters,
    )

    return {
        "apparent_wind_speed_mps": v,
        "relative_wind_angle_deg": beta,
        "turbine_1": t1,
        "turbine_2": t2,
        "total_surge_force_n": (
            t1["surge_force_n"]
            + t2["surge_force_n"]
        ),
        "total_sway_force_n": (
            t1["sway_force_n"]
            + t2["sway_force_n"]
        ),
        "total_yaw_moment_nm": (
            t1["yaw_moment_nm"]
            + t2["yaw_moment_nm"]
        ),
        "total_electrical_power_w": (
            t1["electrical_power_w"]
            + t2["electrical_power_w"]
        ),
    }


def run_tests():

    print("SAILWINT TURBINE AERODYNAMICS")
    print("=" * 70)

    # 1. Zero apparent wind
    result = calculate_vessel_turbines(
        0.0, 270.0, 0.0, 0.0
    )

    assert result["total_electrical_power_w"] == 0
    assert result["total_surge_force_n"] == 0
    assert result["total_sway_force_n"] == 0

    print("Zero apparent wind: PASSED")

    # 2. Headwind
    headwind = calculate_vessel_turbines(
        8.0, 270.0, 1.0, 270.0
    )

    assert math.isclose(
        headwind["apparent_wind_speed_mps"], 9.0
    )
    assert headwind["total_surge_force_n"] < 0

    print("Headwind resistance: PASSED")

    # 3. Tailwind
    tailwind = calculate_vessel_turbines(
        8.0, 270.0, 1.0, 90.0
    )

    assert math.isclose(
        tailwind["apparent_wind_speed_mps"], 7.0
    )
    assert tailwind["total_surge_force_n"] > 0

    print("Tailwind assistance: PASSED")

    # 4. Crosswind
    crosswind = calculate_vessel_turbines(
        8.0, 270.0, 1.0, 0.0
    )

    assert abs(
        crosswind["total_sway_force_n"]
    ) > abs(
        crosswind["total_surge_force_n"]
    )

    print("Crosswind lateral force: PASSED")

    # 5. Generation ordering
    assert (
        headwind["total_electrical_power_w"]
        > crosswind["total_electrical_power_w"]
        > tailwind["total_electrical_power_w"]
    )

    print("Apparent wind generation: PASSED")

    # 6. Symmetric axial loading
    assert math.isclose(
        headwind["total_yaw_moment_nm"],
        0.0,
        abs_tol=1e-9,
    )

    print("Symmetric yaw moment: PASSED")

    # 7. Differential turbine loading
    differential = calculate_vessel_turbines(
        8.0, 270.0, 1.0, 270.0,
        rotor_angle_1=0.0,
        rotor_angle_2=60.0,
    )

    assert abs(
        differential["total_yaw_moment_nm"]
    ) > 1e-6

    print("Differential yaw moment: PASSED")

    # 8. Misalignment reduces generation
    assert (
        differential["total_electrical_power_w"]
        < headwind["total_electrical_power_w"]
    )

    print("Yaw generation loss: PASSED")

    # 9. Inactive rotor still creates drag
    inactive = calculate_turbine_aerodynamics(
        2.0, 0.0, 0.0
    )

    assert inactive["electrical_power_w"] == 0
    assert inactive["aerodynamic_force_n"] > 0

    print("Inactive rotor residual drag: PASSED")

    # 10. Invalid input
    try:
        calculate_turbine_aerodynamics(
            -1.0, 0.0, 0.0
        )
    except ValueError:
        pass
    else:
        raise AssertionError("Invalid wind accepted")

    print("Invalid input rejection: PASSED")

    print("\nHEADING COMPARISON")
    print("-" * 85)

    print(
        f"{'Heading':>8}"
        f"{'Wind m/s':>12}"
        f"{'Power W':>12}"
        f"{'Fx N':>12}"
        f"{'Fy N':>12}"
        f"{'Mz Nm':>12}"
    )

    for heading in range(0, 360, 45):

        result = calculate_vessel_turbines(
            8.0,
            270.0,
            1.0,
            float(heading),
        )

        print(
            f"{heading:8.0f}"
            f"{result['apparent_wind_speed_mps']:12.3f}"
            f"{result['total_electrical_power_w']:12.2f}"
            f"{result['total_surge_force_n']:12.2f}"
            f"{result['total_sway_force_n']:12.2f}"
            f"{result['total_yaw_moment_nm']:12.2f}"
        )

    print("\nALL TURBINE AERODYNAMICS TESTS PASSED")


if __name__ == "__main__":
    run_tests()
