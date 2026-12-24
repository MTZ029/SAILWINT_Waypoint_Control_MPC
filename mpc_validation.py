
"""SAILWINT controlled open-loop versus MPC validation."""

import math
import time
import csv

import mpc_route_controller as mpc


POSITION_TOLERANCE = mpc.POSITION_TOLERANCE

ORIGINAL_SPEED_FUNCTION = mpc.get_actual_speed

EXPERIMENTS = [
    ("A", "Open-loop", False),
    ("B", "Open-loop", True),
    ("C", "MPC", False),
    ("D", "MPC", True),
]


# ============================================================
# 1. INITIALIZE MISSION STATE
# ============================================================

def initialize_state():

    return {
        "position": mpc.START,
        "time": 0.0,
        "remaining_energy": mpc.BATTERY_CAPACITY,
        "distance": 0.0
    }


# ============================================================
# 2. DISTURBANCE CONFIGURATION
# ============================================================

def undisturbed_speed(reference_speed, current_time):

    return reference_speed


# ============================================================
# 3. RUN ONE EXPERIMENT
# ============================================================

def run_experiment(name, strategy, disturbance):

    state = initialize_state()

    history = []

    computation_times = []

    previous_plan = None

    iteration = 0

    optimization_count = 0

    failure_reason = ""

    print("\n" + "=" * 75)

    print(f"EXPERIMENT {name}: {strategy}")

    print(f"Disturbance: {disturbance}")

    print("=" * 75)

    # Select the actual-speed function without changing
    # the original source file.

    if disturbance:

        mpc.get_actual_speed = ORIGINAL_SPEED_FUNCTION

    else:

        mpc.get_actual_speed = undisturbed_speed

    try:

        while (
            math.dist(state["position"], mpc.GOAL)
            > POSITION_TOLERANCE
            and state["time"] < mpc.DEADLINE - 1e-8
        ):

            iteration += 1

            # Open-loop optimizes only once.
            # MPC optimizes at every control interval.

            if strategy == "MPC" or iteration == 1:

                start_clock = time.perf_counter()

                plan = mpc.solve_mpc(
                    state["position"],
                    state["time"],
                    state["remaining_energy"],
                    previous_plan
                )

                elapsed = (
                    time.perf_counter() - start_clock
                )

                computation_times.append(elapsed)

                optimization_count += 1

            else:

                plan = {
                    "segments": previous_plan
                }

            if plan is None or not plan["segments"]:

                failure_reason = "No feasible remaining plan"

                break

            previous_plan = mpc.execute_plan(
                state,
                plan,
                history,
                iteration
            )

            position_error = math.dist(
                state["position"],
                mpc.GOAL
            )

            print(
                f"Time: {state['time']/60:7.3f} min | "
                f"Position: "
                f"({state['position'][0]:8.2f}, "
                f"{state['position'][1]:8.2f}) | "
                f"Remaining distance: "
                f"{position_error:8.2f} m"
            )

    except RuntimeError as error:

        failure_reason = str(error)

    finally:

        # Always restore the original disturbance function.

        mpc.get_actual_speed = ORIGINAL_SPEED_FUNCTION

    # ========================================================
    # 4. CALCULATE PERFORMANCE INDICATORS
    # ========================================================

    final_error = math.dist(
        state["position"],
        mpc.GOAL
    )

    energy_consumed = (
        mpc.BATTERY_CAPACITY
        - state["remaining_energy"]
    )

    reached_goal = (
        final_error <= POSITION_TOLERANCE
    )

    deadline_satisfied = (
        state["time"] <= mpc.DEADLINE + 1e-8
    )

    battery_satisfied = (
        state["remaining_energy"] >= 0
    )

    thrust_satisfied = bool(history) and all(
        0 <= row["thrust"] <= mpc.MAX_THRUST
        for row in history
    )

    mission_success = (
        reached_goal
        and deadline_satisfied
        and battery_satisfied
        and thrust_satisfied
        and not failure_reason
    )

    if not reached_goal and not failure_reason:

        failure_reason = (
            "Destination not reached before deadline"
        )

    arrival_time = (
        state["time"] / 60
        if reached_goal
        else None
    )

    deadline_margin = (
        mpc.DEADLINE - state["time"]
        if reached_goal
        else None
    )

    result = {
        "experiment": name,
        "strategy": strategy,
        "disturbance": disturbance,
        "mission_success": mission_success,
        "destination_reached": reached_goal,
        "deadline_satisfied": deadline_satisfied,
        "battery_satisfied": battery_satisfied,
        "thrust_satisfied": thrust_satisfied,
        "final_position_error_m": final_error,
        "distance_km": state["distance"] / 1000,
        "simulation_duration_min": state["time"] / 60,
        "arrival_time_min": arrival_time,
        "deadline_margin_s": deadline_margin,
        "energy_wh": energy_consumed,
        "final_soc": (
            100 * state["remaining_energy"]
            / mpc.BATTERY_CAPACITY
        ),
        "optimization_count": optimization_count,
        "total_computation_s": sum(computation_times),
        "average_computation_s": (
            sum(computation_times)
            / len(computation_times)
            if computation_times else 0
        ),
        "maximum_computation_s": (
            max(computation_times)
            if computation_times else 0
        ),
        "failure_reason": failure_reason
    }

    save_experiment_history(name, history)

    print("\nEXPERIMENT RESULT")
    print("-" * 75)

    print(
        "Mission:",
        "SUCCESS" if mission_success else "FAILED"
    )

    print(f"Final position error: {final_error:.4f} m")

    print(f"Energy consumed: {energy_consumed:.4f} Wh")

    print(f"Optimization count: {optimization_count}")

    if failure_reason:

        print(f"Reason: {failure_reason}")

    return result


# ============================================================
# 5. SAVE INDIVIDUAL EXPERIMENT DATA
# ============================================================

def save_experiment_history(name, history):

    if not history:

        return

    filename = f"validation_{name}_log.csv"

    with open(
        filename,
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

    print(f"Saved: {filename}")


# ============================================================
# 6. SAVE EXPERIMENT SUMMARY
# ============================================================

def save_summary(results):

    filename = "mpc_validation_summary.csv"

    with open(
        filename,
        "w",
        newline="",
        encoding="utf-8"
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(results[0].keys())
        )

        writer.writeheader()

        writer.writerows(results)

    print(f"\nSaved: {filename}")


# ============================================================
# 7. PRINT FINAL COMPARISON
# ============================================================

def print_comparison(results):

    print("\n" + "=" * 100)

    print("CONTROLLED VALIDATION SUMMARY")

    print("=" * 100)

    print(
        f"{'Test':<6}"
        f"{'Strategy':<12}"
        f"{'Disturbance':<14}"
        f"{'Result':<10}"
        f"{'Time(min)':>12}"
        f"{'Error(m)':>12}"
        f"{'Energy(Wh)':>14}"
        f"{'Solves':>10}"
    )

    print("-" * 100)

    for result in results:

        status = (
            "SUCCESS"
            if result["mission_success"]
            else "FAILED"
        )

        print(
            f"{result['experiment']:<6}"
            f"{result['strategy']:<12}"
            f"{str(result['disturbance']):<14}"
            f"{status:<10}"
            f"{result['simulation_duration_min']:>12.4f}"
            f"{result['final_position_error_m']:>12.4f}"
            f"{result['energy_wh']:>14.4f}"
            f"{result['optimization_count']:>10}"
        )

    print("\nDEADLINE MARGINS")
    print("-" * 75)

    for result in results:

        margin = result["deadline_margin_s"]

        if margin is None:

            print(
                f"Experiment {result['experiment']}: "
                "Destination not reached"
            )

        else:

            print(
                f"Experiment {result['experiment']}: "
                f"{margin:.3f} seconds"
            )

    print("\nVALIDATION CONSISTENCY")
    print("-" * 75)

    open_loop_once = all(
        result["optimization_count"] == 1
        for result in results
        if result["strategy"] == "Open-loop"
    )

    mpc_replanning = all(
        result["optimization_count"] > 1
        for result in results
        if result["strategy"] == "MPC"
    )

    print(
        "Open-loop single optimization:",
        "PASSED" if open_loop_once else "FAILED"
    )

    print(
        "MPC repeated optimization:",
        "PASSED" if mpc_replanning else "FAILED"
    )

    print(
        "Original disturbance function restored:",
        "PASSED"
        if mpc.get_actual_speed is ORIGINAL_SPEED_FUNCTION
        else "FAILED"
    )


# ============================================================
# 8. MAIN PROGRAM
# ============================================================

def main():

    print("SAILWINT MPC EXPERIMENTAL VALIDATION")

    print("=" * 75)

    results = []

    for name, strategy, disturbance in EXPERIMENTS:

        result = run_experiment(
            name,
            strategy,
            disturbance
        )

        results.append(result)

    print_comparison(results)

    save_summary(results)

    print("\nALL VALIDATION EXPERIMENTS COMPLETED")


if __name__ == "__main__":

    main()
