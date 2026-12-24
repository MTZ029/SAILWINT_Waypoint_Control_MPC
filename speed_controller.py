
"""SAILWINT closed-loop PI speed controller."""

from vessel_dynamics import (
    calculate_vessel_dynamics,
    update_velocity
)


# ============================================================
# 1. CONTROLLER PARAMETERS
# ============================================================

KP = 97.55
KI = 100.0

MIN_THRUST = 0.0
MAX_THRUST = 250.0

REFERENCE_SPEED = 2.0

DT = 0.1
SIMULATION_TIME = 60.0


# ============================================================
# 2. PI SPEED CONTROLLER
# ============================================================

class PISpeedController:

    def __init__(
        self,
        kp=KP,
        ki=KI,
        min_thrust=MIN_THRUST,
        max_thrust=MAX_THRUST
    ):

        self.kp = kp
        self.ki = ki

        self.min_thrust = min_thrust
        self.max_thrust = max_thrust

        self.integral = 0.0

    def reset(self):
        """Reset the controller integral."""

        self.integral = 0.0

    def update(
        self,
        reference_speed,
        measured_speed,
        dt
    ):
        """Calculate motor thrust using PI control."""

        if dt <= 0:
            raise ValueError("Time step must be positive")

        # Tracking error
        error = reference_speed - measured_speed

        # Proportional component
        proportional = self.kp * error

        # Candidate integral state
        candidate_integral = (
            self.integral + error * dt
        )

        # Candidate controller output
        candidate_thrust = (
            proportional
            + self.ki * candidate_integral
        )

        # Conditional integration anti-windup
        upper_windup = (
            candidate_thrust > self.max_thrust
            and error > 0
        )

        lower_windup = (
            candidate_thrust < self.min_thrust
            and error < 0
        )

        if not (upper_windup or lower_windup):

            self.integral = candidate_integral

        # Integral component
        integral_output = self.ki * self.integral

        # Unsaturated controller output
        raw_thrust = (
            proportional + integral_output
        )

        # Motor thrust saturation
        thrust = max(
            self.min_thrust,
            min(self.max_thrust, raw_thrust)
        )

        return {
            "error": error,
            "proportional": proportional,
            "integral": integral_output,
            "raw_thrust": raw_thrust,
            "thrust": thrust,
            "saturated": thrust != raw_thrust
        }


# ============================================================
# 3. CLOSED-LOOP SIMULATION
# ============================================================

if __name__ == "__main__":

    print("SAILWINT CLOSED-LOOP SPEED CONTROL")
    print("=" * 75)

    print(f"Kp: {KP}")
    print(f"Ki: {KI}")
    print(f"Reference speed: {REFERENCE_SPEED} m/s")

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

        velocity = 0.0
        maximum_velocity = velocity

        print(f"\nSCENARIO: {name}")
        print("-" * 75)

        for step in range(steps + 1):

            simulation_time = step * DT

            wind_direction = tw

            # Disturbance rejection test:
            # Headwind changes to tailwind at 30 seconds.
            if name == "Changing wind":

                if simulation_time >= 30.0:
                    wind_direction = 270.0

            # Calculate controller output
            control = controller.update(
                REFERENCE_SPEED,
                velocity,
                DT
            )

            # Calculate nonlinear vessel response
            dynamics = calculate_vessel_dynamics(
                velocity,
                psi,
                control["thrust"],
                vw,
                wind_direction
            )

            maximum_velocity = max(
                maximum_velocity,
                velocity
            )

            # Display every five seconds
            if step % round(5 / DT) == 0:

                print(
                    f"Time: {simulation_time:5.1f}s | "
                    f"Speed: {velocity:6.3f}m/s | "
                    f"Error: {control['error']:7.3f} | "
                    f"Thrust: {control['thrust']:7.2f}N | "
                    f"Sat: {control['saturated']}"
                )

            # Integrate vessel dynamics
            if step < steps:

                velocity = update_velocity(
                    velocity,
                    dynamics["acceleration"],
                    DT
                )

        # Final performance indicators
        steady_state_error = (
            REFERENCE_SPEED - velocity
        )

        overshoot = max(
            0.0,
            (
                maximum_velocity - REFERENCE_SPEED
            ) / REFERENCE_SPEED * 100
        )

        print("-" * 75)

        print(
            f"Final velocity: "
            f"{velocity:.4f} m/s"
        )

        print(
            f"Final tracking error: "
            f"{steady_state_error:.6f} m/s"
        )

        print(
            f"Final thrust: "
            f"{control['thrust']:.2f} N"
        )

        print(
            f"Maximum velocity: "
            f"{maximum_velocity:.4f} m/s"
        )

        print(
            f"Overshoot: "
            f"{overshoot:.2f}%"
        )

        print("=" * 75)

    print("\nALL CLOSED-LOOP SIMULATIONS COMPLETED")
