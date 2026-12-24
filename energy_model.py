
"""SAILWINT electrical power and energy consumption model."""

from vessel_dynamics import (
    calculate_vessel_dynamics,
    update_velocity
)

from speed_controller import PISpeedController


# ============================================================
# 1. ENERGY MODEL PARAMETERS
# ============================================================

MOTOR_EFFICIENCY = 0.85
PROPELLER_EFFICIENCY = 0.65
ELECTRONICS_EFFICIENCY = 0.95

TOTAL_EFFICIENCY = (
    MOTOR_EFFICIENCY
    * PROPELLER_EFFICIENCY
    * ELECTRONICS_EFFICIENCY
)

AUXILIARY_POWER = 15.0       # W
BATTERY_CAPACITY = 1000.0     # Wh

REFERENCE_SPEED = 2.0        # m/s
DT = 0.1                     # s
SIMULATION_TIME = 60.0       # s


# ============================================================
# 2. ELECTRICAL POWER MODEL
# ============================================================

def calculate_electrical_power(
    motor_thrust,
    boat_speed,
    efficiency=TOTAL_EFFICIENCY,
    auxiliary_power=AUXILIARY_POWER
):
    """Estimate electrical power consumption in Watts."""

    if not 0 < efficiency <= 1:
        raise ValueError("Invalid propulsion efficiency")

    if motor_thrust < 0:
        raise ValueError("Negative thrust is unsupported")

    if auxiliary_power < 0:
        raise ValueError("Invalid auxiliary power")

    # Useful propulsive power
    useful_power = max(
        0.0,
        motor_thrust * boat_speed
    )

    # Electrical propulsion power
    propulsion_power = useful_power / efficiency

    # Total battery power
    electrical_power = (
        propulsion_power + auxiliary_power
    )

    return {
        "useful_power": useful_power,
        "propulsion_power": propulsion_power,
        "auxiliary_power": auxiliary_power,
        "electrical_power": electrical_power
    }


# ============================================================
# 3. BATTERY ENERGY MODEL
# ============================================================

class BatteryEnergyModel:

    def __init__(
        self,
        capacity_wh=BATTERY_CAPACITY
    ):

        if capacity_wh <= 0:
            raise ValueError(
                "Battery capacity must be positive"
            )

        self.capacity_wh = capacity_wh
        self.energy_consumed_wh = 0.0

    def update(self, electrical_power, dt):
        """Integrate electrical power into energy."""

        if dt <= 0:
            raise ValueError("Invalid time step")

        if electrical_power < 0:
            raise ValueError("Negative power unsupported")

        energy_increment = (
            electrical_power * dt / 3600.0
        )

        self.energy_consumed_wh += energy_increment

        return self.energy_consumed_wh

    @property
    def remaining_energy_wh(self):

        return max(
            0.0,
            self.capacity_wh
            - self.energy_consumed_wh
        )

    @property
    def soc(self):

        return (
            self.remaining_energy_wh
            / self.capacity_wh
            * 100.0
        )

    @property
    def depleted(self):

        return (
            self.energy_consumed_wh
            >= self.capacity_wh
        )


# ============================================================
# 4. CLOSED-LOOP ENERGY SIMULATION
# ============================================================

if __name__ == "__main__":

    print("SAILWINT ENERGY CONSUMPTION MODEL")
    print("=" * 80)

    print(
        f"Combined efficiency: "
        f"{TOTAL_EFFICIENCY * 100:.2f}%"
    )

    print(f"Battery capacity: {BATTERY_CAPACITY} Wh")
    print(f"Auxiliary power: {AUXILIARY_POWER} W")

    scenarios = [
        ("Headwind", 8, 90, 90),
        ("Crosswind", 8, 90, 0),
        ("Tailwind", 8, 90, 270),
        ("No true wind", 0, 90, 270),
        ("Changing wind", 8, 90, 90)
    ]

    steps = round(SIMULATION_TIME / DT)

    for name, vw, tw, psi in scenarios:

        controller = PISpeedController()
        battery = BatteryEnergyModel()

        velocity = 0.0
        distance = 0.0
        elapsed_time = 0.0

        print(f"\nSCENARIO: {name}")
        print("-" * 80)

        for step in range(steps + 1):

            simulation_time = step * DT

            wind_direction = tw

            if (
                name == "Changing wind"
                and simulation_time >= 30.0
            ):
                wind_direction = 270.0

            # PI speed control
            control = controller.update(
                REFERENCE_SPEED,
                velocity,
                DT
            )

            # Nonlinear vessel dynamics
            dynamics = calculate_vessel_dynamics(
                velocity,
                psi,
                control["thrust"],
                vw,
                wind_direction
            )

            # Instantaneous electrical power
            power = calculate_electrical_power(
                control["thrust"],
                velocity
            )

            if step % round(5 / DT) == 0:

                print(
                    f"Time: {simulation_time:5.1f}s | "
                    f"Speed: {velocity:5.3f}m/s | "
                    f"Power: "
                    f"{power['electrical_power']:7.2f}W | "
                    f"Energy: "
                    f"{battery.energy_consumed_wh:6.3f}Wh | "
                    f"SOC: {battery.soc:6.2f}%"
                )

            if step == steps:
                break

            # Integrate battery energy
            battery.update(
                power["electrical_power"],
                DT
            )

            # Integrate travelled distance
            distance += abs(velocity) * DT

            # Integrate vessel velocity
            velocity = update_velocity(
                velocity,
                dynamics["acceleration"],
                DT
            )

            elapsed_time += DT

            if battery.depleted:

                print("BATTERY DEPLETED")
                break

        # Mission performance indicators
        distance_km = distance / 1000.0

        energy_per_km = (
            battery.energy_consumed_wh / distance_km
            if distance_km > 0
            else 0.0
        )

        average_power = (
            battery.energy_consumed_wh
            * 3600.0 / elapsed_time
            if elapsed_time > 0
            else 0.0
        )

        print("-" * 80)

        print(
            f"Total distance: "
            f"{distance:.2f} m"
        )

        print(
            f"Total energy consumed: "
            f"{battery.energy_consumed_wh:.4f} Wh"
        )

        print(
            f"Average electrical power: "
            f"{average_power:.2f} W"
        )

        print(
            f"Energy per kilometre: "
            f"{energy_per_km:.2f} Wh/km"
        )

        print(
            f"Final battery SOC: "
            f"{battery.soc:.4f}%"
        )

        print("=" * 80)

    print("\nALL ENERGY SIMULATIONS COMPLETED")
