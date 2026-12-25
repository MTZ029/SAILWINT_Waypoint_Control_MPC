"""
Preliminary SAILWINT wind turbine generation model.

Inputs:
    Apparent wind speed [m/s]
    Rotor yaw misalignment [deg]

Outputs:
    Available wind power [W]
    Electrical generation [W]
    Yaw power factor [-]
    Operating condition

Simulation only.
"""

import math

from sailwint_parameters import PARAMETERS


def calculate_turbine_power(
    apparent_wind_speed,
    yaw_error_deg=0.0,
    parameters=PARAMETERS,
):

    v = float(apparent_wind_speed)
    yaw = float(yaw_error_deg)

    if not math.isfinite(v) or v < 0:
        raise ValueError("Invalid apparent wind speed")

    if not math.isfinite(yaw):
        raise ValueError("Invalid yaw angle")

    # Normalize yaw misalignment
    yaw = (yaw + 180.0) % 360.0 - 180.0

    area = parameters.rotor_area_m2
    rho = parameters.air_density
    cp = parameters.effective_power_coefficient

    available_power = 0.5 * rho * area * v**3

    # No generation from reverse rotor inflow
    cosine = max(0.0, math.cos(math.radians(yaw)))

    if abs(yaw) >= 90.0:
        cosine = 0.0

    yaw_factor = cosine ** parameters.yaw_power_exponent

    unrestricted_power = (
        available_power * cp * yaw_factor
    )

    if v < parameters.turbine_cut_in_mps:

        electrical_power = 0.0
        operating_mode = "BELOW_CUT_IN"

    elif v >= parameters.turbine_cut_out_mps:

        electrical_power = 0.0
        operating_mode = "SHUTDOWN"

    elif yaw_factor == 0.0:

        electrical_power = 0.0
        operating_mode = "MISALIGNED"

    else:

        electrical_power = min(
            unrestricted_power,
            parameters.turbine_rated_power_w,
        )

        operating_mode = (
            "RATED"
            if electrical_power >= parameters.turbine_rated_power_w
            else "PARTIAL_LOAD"
        )

    return {
        "apparent_wind_speed_mps": v,
        "yaw_error_deg": yaw,
        "available_power_w": available_power,
        "effective_cp": cp,
        "yaw_factor": yaw_factor,
        "electrical_power_w": electrical_power,
        "operating_mode": operating_mode,
    }


def calculate_twin_turbine_power(
    apparent_wind_speed,
    yaw_error_1=0.0,
    yaw_error_2=0.0,
    parameters=PARAMETERS,
):

    turbine_1 = calculate_turbine_power(
        apparent_wind_speed,
        yaw_error_1,
        parameters,
    )

    turbine_2 = calculate_turbine_power(
        apparent_wind_speed,
        yaw_error_2,
        parameters,
    )

    return {
        "turbine_1": turbine_1,
        "turbine_2": turbine_2,
        "total_electrical_power_w": (
            turbine_1["electrical_power_w"]
            + turbine_2["electrical_power_w"]
        ),
    }


def run_tests():

    p = PARAMETERS

    print("SAILWINT WIND TURBINE MODEL")
    print("=" * 70)

    print(f"Vessel mass: {p.vessel_mass_kg:.1f} kg")
    print(f"Rotor diameter: {p.rotor_diameter_m:.2f} m")
    print(f"Rotor area: {p.rotor_area_m2:.4f} m2")
    print(f"Total rotor area: {p.total_rotor_area_m2:.4f} m2")
    print(f"Effective Cp: {p.effective_power_coefficient:.6f}")
    print(f"Rated generation: {p.total_rated_generation_w:.1f} W")

    # Physical coefficient check
    assert 0.0 < p.effective_power_coefficient < 16.0 / 27.0

    # Zero wind
    result = calculate_turbine_power(0.0)
    assert result["electrical_power_w"] == 0.0
    print("\nZero wind: PASSED")

    # Below cut-in
    result = calculate_turbine_power(2.0)
    assert result["electrical_power_w"] == 0.0
    print("Cut-in behavior: PASSED")

    # Rated operating point
    result = calculate_turbine_power(14.0)
    assert math.isclose(
        result["electrical_power_w"],
        1500.0,
        rel_tol=1e-9,
    )
    print("Rated power: PASSED")

    # Above rated
    result = calculate_turbine_power(18.0)
    assert result["electrical_power_w"] <= 1500.0
    print("Power saturation: PASSED")

    # Cut-out
    result = calculate_turbine_power(25.0)
    assert result["electrical_power_w"] == 0.0
    print("Cut-out behavior: PASSED")

    # Yaw losses
    aligned = calculate_turbine_power(8.0, 0.0)
    misaligned = calculate_turbine_power(8.0, 30.0)

    assert (
        misaligned["electrical_power_w"]
        < aligned["electrical_power_w"]
    )
    print("Yaw power loss: PASSED")

    # Symmetry
    left = calculate_turbine_power(8.0, -30.0)
    right = calculate_turbine_power(8.0, 30.0)

    assert math.isclose(
        left["electrical_power_w"],
        right["electrical_power_w"],
    )
    print("Yaw symmetry: PASSED")

    # Perpendicular rotor
    result = calculate_turbine_power(8.0, 90.0)
    assert result["electrical_power_w"] == 0.0
    print("Perpendicular rotor: PASSED")

    # Twin turbine generation
    result = calculate_twin_turbine_power(14.0)

    assert math.isclose(
        result["total_electrical_power_w"],
        3000.0,
        rel_tol=1e-9,
    )
    print("Twin turbine generation: PASSED")

    # Independent yaw angles
    result = calculate_twin_turbine_power(
        8.0, 0.0, 90.0
    )

    assert math.isclose(
        result["total_electrical_power_w"],
        aligned["electrical_power_w"],
    )
    print("Independent turbine yaw: PASSED")

    # Invalid inputs
    for invalid in [-1.0, float("nan"), float("inf")]:
        try:
            calculate_turbine_power(invalid)
        except ValueError:
            pass
        else:
            raise AssertionError("Invalid wind accepted")

    print("Invalid input rejection: PASSED")

    print("\nTWIN TURBINE POWER CURVE")
    print("-" * 70)
    print(f"{'Wind [m/s]':>12} {'Yaw 0 deg':>16} {'Yaw 30 deg':>16}")

    for v in [0, 2, 3, 4, 6, 8, 10, 12, 14, 18, 24, 25]:

        aligned = calculate_twin_turbine_power(v)
        yawed = calculate_twin_turbine_power(v, 30.0, 30.0)

        print(
            f"{v:12.1f}"
            f"{aligned['total_electrical_power_w']:16.2f}"
            f"{yawed['total_electrical_power_w']:16.2f}"
        )

    print("\nALL WIND TURBINE MODEL TESTS PASSED")


if __name__ == "__main__":
    run_tests()
