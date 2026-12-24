
"""SAILWINT MPC arrival-time safety margin analysis."""

import csv
import time
import mpc_route_controller as mpc
import mpc_validation as validation


PHYSICAL_DEADLINE = mpc.DEADLINE

SAFETY_MARGINS = [0, 2, 5, 10, 15]

OUTPUT_FILE = "mpc_safety_margin_summary.csv"


def run_safety_experiment(margin_min):

    planning_deadline = (
        PHYSICAL_DEADLINE - margin_min * 60
    )

    original_deadline = mpc.DEADLINE

    print("\n" + "=" * 75)
    print(f"SAFETY MARGIN: {margin_min} min")
    print("=" * 75)

    print(
        f"Planning deadline: "
        f"{planning_deadline / 60:.2f} min"
    )

    print(
        f"Physical deadline: "
        f"{PHYSICAL_DEADLINE / 60:.2f} min"
    )

    try:

        # Apply the tighter deadline to the
        # existing MPC optimization and execution.

        mpc.DEADLINE = planning_deadline

        result = validation.run_experiment(
            name=f"S{margin_min}",
            strategy="MPC",
            disturbance=True
        )

    finally:

        # Restore the original configuration.

        mpc.DEADLINE = original_deadline

    arrival = result["arrival_time_min"]

    if arrival is not None:

        physical_margin = (
            PHYSICAL_DEADLINE - arrival * 60
        )

    else:

        physical_margin = None

    result["safety_margin_min"] = margin_min

    result["planning_deadline_min"] = (
        planning_deadline / 60
    )

    result["physical_deadline_min"] = (
        PHYSICAL_DEADLINE / 60
    )

    result["physical_deadline_margin_s"] = (
        physical_margin
    )

    result["planning_deadline_success"] = (
        result["mission_success"]
    )

    print("\nSAFETY EXPERIMENT RESULT")
    print("-" * 75)

    print(
        f"Energy: "
        f"{result['energy_wh']:.4f} Wh"
    )

    if physical_margin is not None:

        print(
            f"Actual time reserve: "
            f"{physical_margin:.3f} s"
        )

    else:

        print("Destination not reached")

    return result


def calculate_energy_penalties(results):

    baseline = results[0]

    for result in results:

        if (
            baseline["mission_success"]
            and result["mission_success"]
        ):

            penalty = (
                result["energy_wh"]
                - baseline["energy_wh"]
            )

            result["additional_energy_wh"] = penalty

            result["energy_penalty_percent"] = (
                100 * penalty / baseline["energy_wh"]
            )

        else:

            result["additional_energy_wh"] = None

            result["energy_penalty_percent"] = None


def save_results(results):

    with open(
        OUTPUT_FILE,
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

    print(f"\nSaved: {OUTPUT_FILE}")


def print_summary(results):

    print("\n" + "=" * 100)
    print("SAFETY MARGIN SENSITIVITY ANALYSIS")
    print("=" * 100)

    print(
        f"{'Margin':<10}"
        f"{'Deadline':<12}"
        f"{'Result':<12}"
        f"{'Arrival':>12}"
        f"{'Energy(Wh)':>14}"
        f"{'Reserve(s)':>14}"
        f"{'Penalty(%)':>14}"
    )

    print("-" * 100)

    for result in results:

        status = (
            "SUCCESS"
            if result["mission_success"]
            else "FAILED"
        )

        arrival = result["arrival_time_min"]

        reserve = result[
            "physical_deadline_margin_s"
        ]

        penalty = result[
            "energy_penalty_percent"
        ]

        arrival_text = (
            f"{arrival:.4f}"
            if arrival is not None else "N/A"
        )

        reserve_text = (
            f"{reserve:.2f}"
            if reserve is not None else "N/A"
        )

        penalty_text = (
            f"{penalty:.3f}"
            if penalty is not None else "N/A"
        )

        print(
            f"{result['safety_margin_min']:<10}"
            f"{result['planning_deadline_min']:<12.2f}"
            f"{status:<12}"
            f"{arrival_text:>12}"
            f"{result['energy_wh']:>14.4f}"
            f"{reserve_text:>14}"
            f"{penalty_text:>14}"
        )


def main():

    print("SAILWINT MPC SAFETY MARGIN ANALYSIS")
    print("=" * 75)

    start_clock = time.perf_counter()

    results = []

    for margin in SAFETY_MARGINS:

        result = run_safety_experiment(margin)

        results.append(result)

    calculate_energy_penalties(results)

    print_summary(results)

    save_results(results)

    print(
        "\nOriginal deadline restored:",
        "PASSED"
        if mpc.DEADLINE == PHYSICAL_DEADLINE
        else "FAILED"
    )

    print(
        f"Total computation time: "
        f"{time.perf_counter() - start_clock:.3f} s"
    )

    print("\nALL SAFETY EXPERIMENTS COMPLETED")


if __name__ == "__main__":

    main()
