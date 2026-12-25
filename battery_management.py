"""
SAILWINT bidirectional battery energy model.

Positive battery bus power = discharge.
Negative battery bus power = charge.

Includes:
    Charging and discharging efficiencies
    Battery capacity constraints
    Charging and discharging power limits
    Unused generation
    Unmet electrical demand
    Cumulative energy accounting

Simulation only.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class BatteryParameters:

    capacity_wh: float = 1000.0

    charging_efficiency: float = 0.95
    discharging_efficiency: float = 0.95

    max_charging_power_w: float = 1000.0
    max_discharging_power_w: float = 2500.0

    auxiliary_power_w: float = 15.0

    def __post_init__(self):

        positive_values = (
            self.capacity_wh,
            self.max_charging_power_w,
            self.max_discharging_power_w,
        )

        if not all(
            math.isfinite(v) and v > 0
            for v in positive_values
        ):
            raise ValueError("Invalid battery parameters")

        for efficiency in (
            self.charging_efficiency,
            self.discharging_efficiency,
        ):
            if not 0 < efficiency <= 1:
                raise ValueError("Invalid battery efficiency")

        if (
            not math.isfinite(self.auxiliary_power_w)
            or self.auxiliary_power_w < 0
        ):
            raise ValueError("Invalid auxiliary power")


PARAMETERS = BatteryParameters()


class BidirectionalBattery:

    def __init__(
        self,
        parameters=PARAMETERS,
        initial_soc=100.0,
    ):

        if (
            not math.isfinite(initial_soc)
            or not 0 <= initial_soc <= 100
        ):
            raise ValueError("Invalid initial SOC")

        self.parameters = parameters

        self.energy_wh = (
            parameters.capacity_wh
            * initial_soc / 100.0
        )

        self.initial_energy_wh = self.energy_wh

        self.total_generated_wh = 0.0
        self.total_load_wh = 0.0
        self.total_motor_wh = 0.0
        self.total_auxiliary_wh = 0.0

        self.total_charged_wh = 0.0
        self.total_discharged_wh = 0.0

        self.total_unused_generation_wh = 0.0
        self.total_unmet_demand_wh = 0.0
        self.total_losses_wh = 0.0

        self.elapsed_time_s = 0.0

    @property
    def soc(self):

        return (
            100.0 * self.energy_wh
            / self.parameters.capacity_wh
        )

    @property
    def remaining_energy_wh(self):

        return self.energy_wh

    @property
    def depleted(self):

        return self.energy_wh <= 1e-9

    @property
    def net_energy_consumed_wh(self):

        return (
            self.initial_energy_wh
            - self.energy_wh
        )

    def update(
        self,
        motor_power_w,
        wind_power_w,
        dt,
        auxiliary_power_w=None,
    ):

        p = self.parameters

        if auxiliary_power_w is None:
            auxiliary_power_w = p.auxiliary_power_w

        values = (
            motor_power_w,
            wind_power_w,
            auxiliary_power_w,
        )

        if not all(
            math.isfinite(v) and v >= 0
            for v in values
        ):
            raise ValueError("Invalid electrical power")

        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("Invalid time step")

        hours = dt / 3600.0

        load = (
            motor_power_w
            + auxiliary_power_w
        )

        net = load - wind_power_w

        previous_energy = self.energy_wh

        charging_power = 0.0
        discharging_power = 0.0

        unused_generation = 0.0
        unmet_demand = 0.0

        losses_wh = 0.0

        if net > 0:

            # Maximum bus power available from
            # the remaining stored battery energy.
            available_power = (
                self.energy_wh
                * p.discharging_efficiency
                / hours
            )

            discharging_power = min(
                net,
                p.max_discharging_power_w,
                available_power,
            )

            withdrawn_wh = (
                discharging_power
                * hours
                / p.discharging_efficiency
            )

            self.energy_wh -= withdrawn_wh

            self.total_discharged_wh += withdrawn_wh

            losses_wh = (
                withdrawn_wh
                - discharging_power * hours
            )

            unmet_demand = max(
                0.0,
                net - discharging_power,
            )

        elif net < 0:

            surplus = -net

            remaining_capacity = max(
                0.0,
                p.capacity_wh - self.energy_wh,
            )

            capacity_power_limit = (
                remaining_capacity
                / (p.charging_efficiency * hours)
            )

            charging_power = min(
                surplus,
                p.max_charging_power_w,
                capacity_power_limit,
            )

            stored_wh = (
                charging_power
                * p.charging_efficiency
                * hours
            )

            self.energy_wh += stored_wh

            self.total_charged_wh += stored_wh

            losses_wh = (
                charging_power * hours
                - stored_wh
            )

            unused_generation = max(
                0.0,
                surplus - charging_power,
            )

        # Protect against floating-point roundoff.
        self.energy_wh = max(
            0.0,
            min(p.capacity_wh, self.energy_wh),
        )

        self.total_generated_wh += wind_power_w * hours
        self.total_load_wh += load * hours

        self.total_motor_wh += motor_power_w * hours

        self.total_auxiliary_wh += (
            auxiliary_power_w * hours
        )

        self.total_unused_generation_wh += (
            unused_generation * hours
        )

        self.total_unmet_demand_wh += (
            unmet_demand * hours
        )

        self.total_losses_wh += losses_wh

        self.elapsed_time_s += dt

        if discharging_power > 0:
            mode = "DISCHARGING"

        elif charging_power > 0:
            mode = "CHARGING"

        elif unmet_demand > 0:
            mode = "POWER_UNAVAILABLE"

        elif unused_generation > 0:
            mode = "SURPLUS_UNUSED"

        else:
            mode = "BALANCED"

        return {
            "mode": mode,

            "motor_power_w": motor_power_w,
            "auxiliary_power_w": auxiliary_power_w,
            "wind_power_w": wind_power_w,

            "total_load_w": load,
            "net_bus_demand_w": net,

            "battery_bus_power_w": (
                discharging_power - charging_power
            ),

            "charging_power_w": charging_power,
            "discharging_power_w": discharging_power,

            "unused_generation_w": unused_generation,
            "unmet_demand_w": unmet_demand,

            "energy_change_wh": (
                self.energy_wh - previous_energy
            ),

            "battery_energy_wh": self.energy_wh,
            "soc_percent": self.soc,

            "net_energy_consumed_wh": (
                self.net_energy_consumed_wh
            ),

            "battery_losses_wh": losses_wh,

            "power_available": unmet_demand <= 1e-8,
        }

    def get_summary(self):

        served_load_wh = (
            self.total_load_wh
            - self.total_unmet_demand_wh
        )

        # Conservation of energy:
        # initial battery + generation
        # = final battery + served loads
        #   + unused generation + losses
        balance_error = (
            self.initial_energy_wh
            + self.total_generated_wh
            - self.energy_wh
            - served_load_wh
            - self.total_unused_generation_wh
            - self.total_losses_wh
        )

        return {
            "elapsed_time_s": self.elapsed_time_s,

            "initial_energy_wh": self.initial_energy_wh,
            "remaining_energy_wh": self.energy_wh,
            "soc_percent": self.soc,

            "generated_energy_wh": self.total_generated_wh,
            "requested_load_energy_wh": self.total_load_wh,
            "served_load_energy_wh": served_load_wh,

            "motor_energy_wh": self.total_motor_wh,
            "auxiliary_energy_wh": self.total_auxiliary_wh,

            "charged_energy_wh": self.total_charged_wh,
            "discharged_energy_wh": self.total_discharged_wh,

            "unused_generation_wh": (
                self.total_unused_generation_wh
            ),

            "unmet_demand_wh": (
                self.total_unmet_demand_wh
            ),

            "battery_losses_wh": self.total_losses_wh,

            "net_energy_consumed_wh": (
                self.net_energy_consumed_wh
            ),

            "energy_balance_error_wh": balance_error,
        }


def run_tests():

    print("SAILWINT BIDIRECTIONAL BATTERY")
    print("=" * 70)

    # 1. Discharging
    battery = BidirectionalBattery(initial_soc=100)

    result = battery.update(
        motor_power_w=200,
        wind_power_w=0,
        dt=3600,
        auxiliary_power_w=0,
    )

    assert result["mode"] == "DISCHARGING"

    assert math.isclose(
        battery.energy_wh,
        1000 - 200 / 0.95,
    )

    print("Battery discharging: PASSED")

    # 2. Charging
    battery = BidirectionalBattery(initial_soc=50)

    result = battery.update(
        motor_power_w=100,
        wind_power_w=300,
        dt=3600,
        auxiliary_power_w=0,
    )

    assert result["mode"] == "CHARGING"

    assert math.isclose(
        battery.energy_wh,
        690.0,
    )

    print("Battery charging: PASSED")

    # 3. Balanced generation and consumption
    battery = BidirectionalBattery(initial_soc=50)

    result = battery.update(
        motor_power_w=185,
        wind_power_w=200,
        dt=3600,
    )

    assert result["mode"] == "BALANCED"
    assert battery.energy_wh == 500.0

    print("Direct renewable supply: PASSED")

    # 4. Full battery
    battery = BidirectionalBattery(initial_soc=100)

    result = battery.update(
        motor_power_w=0,
        wind_power_w=500,
        dt=3600,
        auxiliary_power_w=0,
    )

    assert battery.soc == 100.0
    assert result["unused_generation_w"] == 500.0

    print("Full battery protection: PASSED")

    # 5. Empty battery
    battery = BidirectionalBattery(initial_soc=0)

    result = battery.update(
        motor_power_w=100,
        wind_power_w=0,
        dt=3600,
        auxiliary_power_w=0,
    )

    assert battery.depleted
    assert result["unmet_demand_w"] == 100.0
    assert not result["power_available"]

    print("Empty battery protection: PASSED")

    # 6. Charging power limit
    battery = BidirectionalBattery(initial_soc=10)

    result = battery.update(
        motor_power_w=0,
        wind_power_w=3000,
        dt=60,
        auxiliary_power_w=0,
    )

    assert result["charging_power_w"] == 1000.0
    assert result["unused_generation_w"] == 2000.0

    print("Charging power constraint: PASSED")

    # 7. Discharging power limit
    battery = BidirectionalBattery(initial_soc=100)

    result = battery.update(
        motor_power_w=3000,
        wind_power_w=0,
        dt=60,
        auxiliary_power_w=0,
    )

    assert result["discharging_power_w"] == 2500.0
    assert result["unmet_demand_w"] == 500.0

    print("Discharging power constraint: PASSED")

    # 8. Charging near full capacity
    battery = BidirectionalBattery(initial_soc=99)

    battery.update(
        motor_power_w=0,
        wind_power_w=1000,
        dt=3600,
        auxiliary_power_w=0,
    )

    assert math.isclose(battery.soc, 100.0)

    print("Capacity constraint: PASSED")

    # 9. Energy conservation across mixed conditions
    battery = BidirectionalBattery(initial_soc=80)

    for motor, wind in [
        (200, 560),
        (500, 100),
        (100, 800),
        (300, 0),
        (0, 3000),
        (3000, 0),
    ]:

        battery.update(
            motor_power_w=motor,
            wind_power_w=wind,
            dt=600,
        )

    summary = battery.get_summary()

    assert abs(
        summary["energy_balance_error_wh"]
    ) < 1e-8

    print("Energy conservation: PASSED")

    # 10. Wind can supply loads with an empty battery
    battery = BidirectionalBattery(initial_soc=0)

    result = battery.update(
        motor_power_w=100,
        wind_power_w=200,
        dt=3600,
        auxiliary_power_w=0,
    )

    assert result["power_available"]
    assert battery.energy_wh > 0

    print("Renewable supply with empty battery: PASSED")

    # 11. Invalid input
    try:
        battery.update(-100, 0, 1)
    except ValueError:
        pass
    else:
        raise AssertionError("Invalid power accepted")

    print("Invalid input rejection: PASSED")

    print("\nSIMULATED WIND-POWERED MISSION")
    print("-" * 70)

    battery = BidirectionalBattery(initial_soc=80)

    scenarios = [
        ("Headwind", 480, 797),
        ("Crosswind", 150, 573),
        ("Tailwind", 0, 375),
        ("Weak wind", 80, 0),
    ]

    print(
        f"{'Condition':>12}"
        f"{'Motor W':>12}"
        f"{'Wind W':>12}"
        f"{'SOC %':>12}"
        f"{'Mode':>18}"
    )

    for name, motor, wind in scenarios:

        result = battery.update(
            motor_power_w=motor,
            wind_power_w=wind,
            dt=1800,
        )

        print(
            f"{name:>12}"
            f"{motor:12.1f}"
            f"{wind:12.1f}"
            f"{battery.soc:12.2f}"
            f"{result['mode']:>18}"
        )

    print("\nENERGY ACCOUNTING")
    print("-" * 70)

    for key, value in battery.get_summary().items():

        print(f"{key:35s}: {value:.6f}")

    assert abs(
        battery.get_summary()["energy_balance_error_wh"]
    ) < 1e-8

    print("\nALL BATTERY MANAGEMENT TESTS PASSED")


if __name__ == "__main__":
    run_tests()
