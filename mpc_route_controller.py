
"""SAILWINT closed-loop predictive route controller."""

import math
import time
import csv

import predictive_route_optimizer as optimizer

from predictive_wind_field import get_predicted_wind

from wind_model import (
    calculate_apparent_wind,
    calculate_aerodynamic_force
)

from hydrodynamic_model import (
    calculate_propulsion_requirement
)

from energy_model import calculate_electrical_power


# ============================================================
# 1. CONTROLLER PARAMETERS
# ============================================================

REPLAN_INTERVAL = 600.0
DT = 10.0

START = optimizer.START
GOAL = optimizer.GOAL

DEADLINE = optimizer.MAX_DURATION
BATTERY_CAPACITY = optimizer.BATTERY_CAPACITY
MAX_THRUST = optimizer.MAX_THRUST

DISTURBANCE_START = 1800.0
DISTURBANCE_END = 2400.0
DISTURBANCE_FACTOR = 0.8

POSITION_TOLERANCE = 0.01

CSV_FILE = "mpc_mission_log.csv"


# ============================================================
# 2. CHECK REMAINING MISSION FEASIBILITY
# ============================================================

def check_plan(segments, remaining_energy):

    if any(s is None for s in segments):
        return None

    energy = sum(
        s["energy_wh"] for s in segments
    )

    if energy > remaining_energy:
        return None

    if segments[-1]["arrival_time"] > DEADLINE:
        return None

    return {
        "segments": segments,
        "energy_wh": energy,
        "arrival_time": segments[-1]["arrival_time"]
    }


# ============================================================
# 3. EVALUATE AN EXISTING PLAN
# ============================================================

def evaluate_plan(
    position,
    targets,
    speeds,
    current_time,
    remaining_energy
):

    segments = []
    start = position
    departure = current_time

    for target, speed in zip(targets, speeds):

        if math.dist(start, target) < POSITION_TOLERANCE:
            continue

        segment = optimizer.evaluate_segment(
            start,
            target,
            speed,
            departure
        )

        if segment is None:
            return None

        segments.append(segment)

        departure = segment["arrival_time"]
        start = target

    if not segments:
        return None

    return check_plan(
        segments,
        remaining_energy
    )


# ============================================================
# 4. SOLVE UPDATED ROUTE OPTIMIZATION
# ============================================================

def solve_mpc(
    position,
    current_time,
    remaining_energy,
    previous_plan=None
):

    best = None

    # Preserve the remaining previous plan
    # as a candidate whenever feasible.

    if previous_plan:

        targets = [
            s["end"] for s in previous_plan
        ]

        speeds = [
            s["speed"] for s in previous_plan
        ]

        best = evaluate_plan(
            position,
            targets,
            speeds,
            current_time,
            remaining_energy
        )

    # --------------------------------------------------------
    # Direct route candidates
    # --------------------------------------------------------

    for speed in optimizer.SPEEDS:

        segment = optimizer.evaluate_segment(
            position,
            GOAL,
            speed,
            current_time
        )

        candidate = check_plan(
            [segment],
            remaining_energy
        )

        if candidate is None:
            continue

        if (
            best is None
            or candidate["energy_wh"] < best["energy_wh"]
        ):
            best = candidate

    # --------------------------------------------------------
    # Two-segment route candidates
    # --------------------------------------------------------

    waypoints = optimizer.generate_waypoints()

    # Include the previous refined static waypoint.

    waypoints.append(
        optimizer.STATIC_WAYPOINT
    )

    # Include targets from the previous MPC solution.

    if previous_plan:

        for segment in previous_plan:

            target = segment["end"]

            if target != GOAL:
                waypoints.append(target)

    waypoints = list(dict.fromkeys(waypoints))

    for waypoint in waypoints:

        distance_1 = math.dist(
            position, waypoint
        )

        distance_2 = math.dist(
            waypoint, GOAL
        )

        if (
            distance_1 < POSITION_TOLERANCE
            or distance_2 < POSITION_TOLERANCE
        ):
            continue

        # Reject routes that cannot meet the deadline
        # even at maximum candidate speed.

        minimum_duration = (
            (distance_1 + distance_2)
            / max(optimizer.SPEEDS)
        )

        if current_time + minimum_duration > DEADLINE:
            continue

        for speed_1 in optimizer.SPEEDS:

            departure_2 = (
                current_time
                + distance_1 / speed_1
            )

            if (
                departure_2
                + distance_2 / max(optimizer.SPEEDS)
                > DEADLINE
            ):
                continue

            segment_1 = optimizer.evaluate_segment(
                position,
                waypoint,
                speed_1,
                current_time
            )

            if segment_1 is None:
                continue

            if segment_1["energy_wh"] > remaining_energy:
                continue

            # Segment energy is nonnegative.
            # This candidate cannot improve the best plan.

            if (
                best is not None
                and segment_1["energy_wh"] >= best["energy_wh"]
            ):
                continue

            for speed_2 in optimizer.SPEEDS:

                if (
                    departure_2 + distance_2 / speed_2
                    > DEADLINE
                ):
                    continue

                segment_2 = optimizer.evaluate_segment(
                    waypoint,
                    GOAL,
                    speed_2,
                    departure_2
                )

                candidate = check_plan(
                    [segment_1, segment_2],
                    remaining_energy
                )

                if candidate is None:
                    continue

                if (
                    best is None
                    or candidate["energy_wh"] < best["energy_wh"]
                ):
                    best = candidate

    return best


# ============================================================
# 5. SIMULATED VESSEL SPEED DISTURBANCE
# ============================================================

def get_actual_speed(reference_speed, current_time):

    if DISTURBANCE_START <= current_time < DISTURBANCE_END:

        return (
            DISTURBANCE_FACTOR * reference_speed
        )

    return reference_speed


# ============================================================
# 6. CALCULATE SIMULATED POWER
# ============================================================

def calculate_actual_power(
    position,
    heading,
    speed,
    current_time
):

    wind = get_predicted_wind(
        position[0],
        position[1],
        current_time
    )

    apparent = calculate_apparent_wind(
        wind["wind_speed_mps"],
        wind["wind_direction_deg"],
        speed,
        heading
    )

    aerodynamic = calculate_aerodynamic_force(
        apparent["apparent_speed"],
        apparent["relative_angle"]
    )

    propulsion = calculate_propulsion_requirement(
        speed,
        aerodynamic["surge_force"]
    )

    thrust = propulsion["required_thrust"]

    if thrust < 0 or thrust > MAX_THRUST:

        raise RuntimeError(
            "Executed speed requires infeasible thrust: "
            f"{thrust:.2f} N"
        )

    power = calculate_electrical_power(
        thrust,
        speed
    )

    return {
        "power": power["electrical_power"],
        "thrust": thrust,
        "wind_speed": wind["wind_speed_mps"]
    }


# ============================================================
# 7. EXECUTE ONE CONTROL INTERVAL
# ============================================================

def execute_plan(state, plan, history, iteration):

    segments = list(plan["segments"])

    end_time = min(
        state["time"] + REPLAN_INTERVAL,
        DEADLINE
    )

    while (
        state["time"] < end_time - 1e-8
        and segments
    ):

        target = segments[0]["end"]
        reference_speed = segments[0]["speed"]

        x, y = state["position"]

        dx = target[0] - x
        dy = target[1] - y

        distance = math.hypot(dx, dy)

        if distance < POSITION_TOLERANCE:

            state["position"] = target
            segments.pop(0)
            continue

        heading = math.degrees(
            math.atan2(dx, dy)
        ) % 360

        actual_speed = get_actual_speed(
            reference_speed,
            state["time"]
        )

        # Shorten the step when reaching a waypoint,
        # replanning instant or disturbance boundary.

        dt = min(
            DT,
            end_time - state["time"],
            distance / actual_speed
        )

        for boundary in [
            DISTURBANCE_START,
            DISTURBANCE_END
        ]:

            if state["time"] < boundary:

                dt = min(
                    dt,
                    boundary - state["time"]
                )

        travelled = actual_speed * dt

        midpoint = (
            x + dx / distance * travelled / 2,
            y + dy / distance * travelled / 2
        )

        power = calculate_actual_power(
            midpoint,
            heading,
            actual_speed,
            state["time"] + dt / 2
        )

        energy_used = (
            power["power"] * dt / 3600
        )

        if energy_used > state["remaining_energy"]:

            raise RuntimeError(
                "Insufficient battery energy"
            )

        state["position"] = (
            x + dx / distance * travelled,
            y + dy / distance * travelled
        )

        state["time"] += dt

        state["remaining_energy"] -= energy_used

        state["distance"] += travelled

        history.append({
            "iteration": iteration,
            "time_s": state["time"],
            "x": state["position"][0],
            "y": state["position"][1],
            "reference_speed": reference_speed,
            "actual_speed": actual_speed,
            "heading": heading,
            "wind_speed": power["wind_speed"],
            "thrust": power["thrust"],
            "electrical_power": power["power"],
            "energy_consumed_wh": (
                BATTERY_CAPACITY
                - state["remaining_energy"]
            ),
            "soc": (
                100 * state["remaining_energy"]
                / BATTERY_CAPACITY
            )
        })

        if math.dist(
            state["position"], target
        ) < POSITION_TOLERANCE:

            state["position"] = target

            segments.pop(0)

        if math.dist(
            state["position"], GOAL
        ) < POSITION_TOLERANCE:

            break

    return segments


# ============================================================
# 8. SAVE SIMULATION DATA
# ============================================================

def save_history(history):

    if not history:
        return

    with open(
        CSV_FILE,
        "w",
        newline="",
        encoding="utf-8"
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(history[0].keys())
        )

        writer.writeheader()
        writer.writerows(history)

    print(f"\nMission log saved: {CSV_FILE}")


# ============================================================
# 9. CLOSED-LOOP MISSION SIMULATION
# ============================================================

def run_mission():

    state = {
        "position": START,
        "time": 0.0,
        "remaining_energy": BATTERY_CAPACITY,
        "distance": 0.0
    }

    history = []
    previous_plan = None

    iteration = 0
    computation_times = []

    print("SAILWINT CLOSED-LOOP MPC")
    print("=" * 75)

    print(f"Start: {START}")
    print(f"Goal: {GOAL}")
    print(f"Deadline: {DEADLINE/60:.1f} min")

    print(
        f"Replanning interval: "
        f"{REPLAN_INTERVAL/60:.1f} min"
    )

    print(
        "Disturbance: 20% speed reduction "
        "between minutes 30 and 40"
    )

    try:

        while (
            math.dist(state["position"], GOAL)
            > POSITION_TOLERANCE
            and state["time"] < DEADLINE - 1e-8
        ):

            iteration += 1

            print(f"\nMPC ITERATION {iteration}")
            print("=" * 75)

            print(
                f"Mission time: "
                f"{state['time']/60:.3f} min"
            )

            print(
                f"Position: "
                f"({state['position'][0]:.2f}, "
                f"{state['position'][1]:.2f}) m"
            )

            print(
                f"Remaining time: "
                f"{(DEADLINE-state['time'])/60:.3f} min"
            )

            print(
                f"Remaining energy: "
                f"{state['remaining_energy']:.3f} Wh"
            )

            start_clock = time.perf_counter()

            plan = solve_mpc(
                state["position"],
                state["time"],
                state["remaining_energy"],
                previous_plan
            )

            elapsed = (
                time.perf_counter() - start_clock
            )

            computation_times.append(elapsed)

            if plan is None:

                print("No feasible remaining mission")
                break

            print("\nOPTIMAL REMAINING PLAN")
            print("-" * 60)

            for i, segment in enumerate(
                plan["segments"], start=1
            ):

                print(
                    f"Segment {i} | "
                    f"Target: {segment['end']} | "
                    f"Speed: {segment['speed']:.2f} m/s"
                )

            print(
                f"Predicted remaining energy: "
                f"{plan['energy_wh']:.4f} Wh"
            )

            print(
                f"Predicted arrival: "
                f"{plan['arrival_time']/60:.4f} min"
            )

            print(
                f"Computation time: "
                f"{elapsed:.3f} s"
            )

            if (
                DISTURBANCE_START
                <= state["time"]
                < DISTURBANCE_END
            ):

                print(
                    "DISTURBANCE ACTIVE: "
                    "Actual speed = 80% of reference"
                )

            previous_plan = execute_plan(
                state,
                plan,
                history,
                iteration
            )

            print("\nEXECUTED CONTROL INTERVAL")

            print(
                f"New position: "
                f"({state['position'][0]:.2f}, "
                f"{state['position'][1]:.2f}) m"
            )

            print(
                f"New mission time: "
                f"{state['time']/60:.3f} min"
            )

            print(
                f"Remaining SOC: "
                f"{100*state['remaining_energy']/BATTERY_CAPACITY:.4f}%"
            )

    except RuntimeError as error:

        print(f"\nSIMULATION STOPPED: {error}")

    finally:

        save_history(history)

    # ========================================================
    # 10. FINAL MISSION PERFORMANCE
    # ========================================================

    final_error = math.dist(
        state["position"], GOAL
    )

    energy_consumed = (
        BATTERY_CAPACITY
        - state["remaining_energy"]
    )

    reached_goal = (
        final_error <= POSITION_TOLERANCE
    )

    deadline_satisfied = (
        state["time"] <= DEADLINE + 1e-8
    )

    battery_satisfied = (
        state["remaining_energy"] >= 0
    )

    print("\nFINAL MPC MISSION PERFORMANCE")
    print("=" * 75)

    print(f"MPC iterations: {iteration}")

    print(
        f"Final position: "
        f"{state['position']}"
    )

    print(
        f"Final position error: "
        f"{final_error:.4f} m"
    )

    print(
        f"Total distance: "
        f"{state['distance']/1000:.4f} km"
    )

    print(
        f"Mission duration: "
        f"{state['time']/60:.4f} min"
    )

    print(
        f"Energy consumed: "
        f"{energy_consumed:.4f} Wh"
    )

    print(
        f"Final SOC: "
        f"{100*state['remaining_energy']/BATTERY_CAPACITY:.4f}%"
    )

    if computation_times:

        print(
            f"Average computation time: "
            f"{sum(computation_times)/len(computation_times):.3f} s"
        )

        print(
            f"Maximum computation time: "
            f"{max(computation_times):.3f} s"
        )

        print(
            f"Total computation time: "
            f"{sum(computation_times):.3f} s"
        )

    print("\nMISSION VALIDATION")
    print("=" * 75)

    print(
        "Destination reached:",
        "PASSED" if reached_goal else "FAILED"
    )

    print(
        "Mission deadline:",
        "PASSED" if deadline_satisfied else "FAILED"
    )

    print(
        "Battery constraint:",
        "PASSED" if battery_satisfied else "FAILED"
    )

    if history:

        thrust_valid = all(
            0 <= row["thrust"] <= MAX_THRUST
            for row in history
        )

        print(
            "Executed thrust constraint:",
            "PASSED" if thrust_valid else "FAILED"
        )

    mission_success = (
        reached_goal
        and deadline_satisfied
        and battery_satisfied
    )

    print(
        "\nMISSION RESULT:",
        "SUCCESS" if mission_success else "FAILED"
    )


if __name__ == "__main__":

    run_mission()
