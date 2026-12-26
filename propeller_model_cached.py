"""
SAILWINT underwater propulsion model.

Forward propulsion only.
Quasi-steady propeller characteristics.

All propeller coefficients are provisional.
Simulation only.
"""

import math
from dataclasses import dataclass
from functools import cached_property


@dataclass(frozen=True)
class PropellerParameters:

    water_density: float = 1025.0
    diameter_m: float = 0.25

    kt_zero: float = 0.20
    kt_slope: float = 0.15

    kq_zero: float = 0.03
    kq_slope: float = 0.015

    motor_efficiency: float = 0.85
    electronics_efficiency: float = 0.95

    max_rpm: float = 2500.0
    rated_electrical_power_w: float = 1000.0

    @cached_property
    def total_efficiency(self):
        return (
            self.motor_efficiency
            * self.electronics_efficiency
        )


PARAMETERS = PropellerParameters()


def calculate_propeller(
    rpm,
    boat_speed,
    parameters=PARAMETERS,
):

    rpm = float(rpm)
    u = float(boat_speed)

    if not math.isfinite(rpm) or rpm < 0:
        raise ValueError("Invalid propeller RPM")

    if not math.isfinite(u) or u < 0:
        raise ValueError("Invalid forward vessel speed")

    p = parameters

    n = rpm / 60.0

    if n == 0:

        return {
            "rpm": 0.0,
            "advance_ratio": None,
            "kt": 0.0,
            "kq": 0.0,
            "thrust_n": 0.0,
            "torque_nm": 0.0,
            "shaft_power_w": 0.0,
            "electrical_power_w": 0.0,
            "propeller_efficiency": None,
            "feasible": True,
        }

    # Advance ratio
    j = u / (n * p.diameter_m)

    # Provisional open-water characteristics
    kt = max(
        0.0,
        p.kt_zero - p.kt_slope * j,
    )

    kq = max(
        0.0,
        p.kq_zero - p.kq_slope * j,
    )

    # Hydrodynamic thrust
    thrust = (
        p.water_density
        * n**2
        * p.diameter_m**4
        * kt
    )

    # Shaft torque
    torque = (
        p.water_density
        * n**2
        * p.diameter_m**5
        * kq
    )

    shaft_power = (
        2.0 * math.pi * n * torque
    )

    electrical_power = (
        shaft_power / p.total_efficiency
    )

    useful_power = thrust * u

    propeller_efficiency = (
        useful_power / shaft_power
        if shaft_power > 0
        else None
    )

    feasible = (
        rpm <= p.max_rpm + 1e-8
        and electrical_power
        <= p.rated_electrical_power_w + 1e-8
        and kt > 0
        and kq > 0
        and propeller_efficiency is not None
        and propeller_efficiency <= 1.0
    )

    return {
        "rpm": rpm,
        "advance_ratio": j,
        "kt": kt,
        "kq": kq,
        "thrust_n": thrust,
        "torque_nm": torque,
        "shaft_power_w": shaft_power,
        "electrical_power_w": electrical_power,
        "propeller_efficiency": propeller_efficiency,
        "feasible": feasible,
    }


def calculate_maximum_rpm(
    boat_speed,
    parameters=PARAMETERS,
):

    p = parameters

    if (
        not math.isfinite(boat_speed)
        or boat_speed < 0
    ):
        raise ValueError("Invalid vessel speed")

    low = 0.0
    high = p.max_rpm

    # Find RPM satisfying motor power constraint
    for _ in range(60):

        middle = (low + high) / 2.0

        result = calculate_propeller(
            middle,
            boat_speed,
            p,
        )

        if (
            result["electrical_power_w"]
            <= p.rated_electrical_power_w
        ):
            low = middle
        else:
            high = middle

    return low


def solve_propeller_rpm(
    required_thrust,
    boat_speed,
    parameters=PARAMETERS,
):

    required_thrust = float(required_thrust)

    if (
        not math.isfinite(required_thrust)
        or required_thrust < 0
    ):
        raise ValueError("Invalid required thrust")

    if required_thrust == 0:

        result = calculate_propeller(
            0.0,
            boat_speed,
            parameters,
        )

        result["requested_thrust_n"] = 0.0
        result["thrust_shortfall_n"] = 0.0
        result["saturated"] = False

        return result

    maximum_rpm = calculate_maximum_rpm(
        boat_speed,
        parameters,
    )

    maximum = calculate_propeller(
        maximum_rpm,
        boat_speed,
        parameters,
    )

    # No feasible positive-thrust operating point
    if not maximum["feasible"]:

        result = calculate_propeller(
            0.0,
            boat_speed,
            parameters,
        )

        result["requested_thrust_n"] = required_thrust
        result["thrust_shortfall_n"] = required_thrust
        result["saturated"] = True

        return result

    # Requested thrust exceeds motor capability
    if required_thrust > maximum["thrust_n"]:

        maximum["requested_thrust_n"] = required_thrust

        maximum["thrust_shortfall_n"] = (
            required_thrust - maximum["thrust_n"]
        )

        maximum["saturated"] = True

        return maximum

    # Inverse thrust calculation by bisection
    low = 0.0
    high = maximum_rpm

    for _ in range(60):

        middle = (low + high) / 2.0

        result = calculate_propeller(
            middle,
            boat_speed,
            parameters,
        )

        if result["thrust_n"] < required_thrust:
            low = middle
        else:
            high = middle

    result = calculate_propeller(
        high,
        boat_speed,
        parameters,
    )

    if not result["feasible"]:
        raise RuntimeError(
            "Inverse solution outside operating region"
        )

    result["requested_thrust_n"] = required_thrust

    result["thrust_shortfall_n"] = max(
        0.0,
        required_thrust - result["thrust_n"],
    )

    result["saturated"] = False

    return result


def calculate_twin_thrusters(
    total_required_thrust,
    boat_speed,
    parameters=PARAMETERS,
):

    # Initial symmetric thrust allocation
    thrust_per_motor = total_required_thrust / 2.0

    port = solve_propeller_rpm(
        thrust_per_motor,
        boat_speed,
        parameters,
    )

    starboard = solve_propeller_rpm(
        thrust_per_motor,
        boat_speed,
        parameters,
    )

    return {
        "port": port,
        "starboard": starboard,

        "requested_thrust_n": total_required_thrust,

        "total_thrust_n": (
            port["thrust_n"]
            + starboard["thrust_n"]
        ),

        "total_electrical_power_w": (
            port["electrical_power_w"]
            + starboard["electrical_power_w"]
        ),

        "total_shaft_power_w": (
            port["shaft_power_w"]
            + starboard["shaft_power_w"]
        ),

        "saturated": (
            port["saturated"]
            or starboard["saturated"]
        ),
    }


def run_tests():

    print("SAILWINT PROPELLER MODEL")
    print("=" * 70)

    # 1. Stationary propeller
    result = calculate_propeller(0.0, 0.0)

    assert result["thrust_n"] == 0.0
    assert result["electrical_power_w"] == 0.0

    print("Zero RPM: PASSED")

    # 2. Bollard thrust
    result = calculate_propeller(1000.0, 0.0)

    assert result["thrust_n"] > 0
    assert result["electrical_power_w"] > 0

    print("Stationary vessel power: PASSED")

    # 3. Increasing RPM increases thrust
    low = calculate_propeller(500.0, 0.5)
    high = calculate_propeller(1000.0, 0.5)

    assert high["thrust_n"] > low["thrust_n"]

    print("RPM-thrust relationship: PASSED")

    # 4. Advance ratio effect
    stationary = calculate_propeller(1000.0, 0.0)
    moving = calculate_propeller(1000.0, 1.0)

    assert moving["thrust_n"] < stationary["thrust_n"]

    print("Advance ratio behavior: PASSED")

    # 5. Electrical energy consistency
    assert (
        moving["electrical_power_w"]
        >= moving["shaft_power_w"]
        >= moving["thrust_n"] * 1.0
    )

    print("Energy consistency: PASSED")

    # 6. Inverse propeller model
    result = solve_propeller_rpm(50.0, 1.0)

    assert math.isclose(
        result["thrust_n"],
        50.0,
        abs_tol=1e-6,
    )

    assert not result["saturated"]

    print("Inverse RPM calculation: PASSED")

    # 7. Zero thrust request
    result = solve_propeller_rpm(0.0, 1.0)

    assert result["rpm"] == 0.0

    print("Zero thrust request: PASSED")

    # 8. Power and RPM constraints
    result = solve_propeller_rpm(10000.0, 1.0)

    assert result["saturated"]
    assert result["thrust_shortfall_n"] > 0

    assert (
        result["electrical_power_w"]
        <= PARAMETERS.rated_electrical_power_w
        + 1e-6
    )

    assert result["rpm"] <= PARAMETERS.max_rpm

    print("Motor saturation: PASSED")

    # 9. Twin thruster allocation
    result = calculate_twin_thrusters(
        100.0,
        1.0,
    )

    assert math.isclose(
        result["total_thrust_n"],
        100.0,
        abs_tol=1e-6,
    )

    assert math.isclose(
        result["port"]["rpm"],
        result["starboard"]["rpm"],
    )

    print("Twin thruster allocation: PASSED")

    # 10. Invalid input
    try:
        calculate_propeller(-100.0, 1.0)
    except ValueError:
        pass
    else:
        raise AssertionError("Invalid RPM accepted")

    print("Invalid input rejection: PASSED")

    print("\nTWIN THRUSTER PERFORMANCE")
    print("-" * 75)

    print(
        f"{'Thrust N':>10}"
        f"{'Speed m/s':>12}"
        f"{'RPM/motor':>12}"
        f"{'Torque Nm':>12}"
        f"{'Power W':>12}"
        f"{'Limited':>10}"
    )

    for thrust in [0, 25, 50, 100, 200, 300, 500]:

        result = calculate_twin_thrusters(
            thrust,
            1.0,
        )

        print(
            f"{result['total_thrust_n']:10.2f}"
            f"{1.0:12.2f}"
            f"{result['port']['rpm']:12.2f}"
            f"{result['port']['torque_nm']:12.3f}"
            f"{result['total_electrical_power_w']:12.2f}"
            f"{str(result['saturated']):>10}"
        )

    print("\nALL PROPELLER MODEL TESTS PASSED")


if __name__ == "__main__":
    run_tests()

