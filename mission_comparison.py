"""SAILWINT simulation-only mission performance comparison."""

from predictive_wind_field import get_predicted_wind
from weather_provider import WeatherProvider
import csv
import json
import math

from dataclasses import asdict
from pathlib import Path

from baseline_solver import (
    solve_conventional_baseline,
    solve_optimized_direct_baseline,
    simulate_controller,
    CONVENTIONAL_SPEED
)

from incremental_vessel_controller import (
    IncrementalVesselController
)

from mission_planner import MissionConfig


# ============================================================
# 1. MPC MISSION SIMULATION
# ============================================================

def solve_mpc_mission(
    config,
    initial_heading=270.0,
    disturbed=False,
    reserve=300.0,
    sample_interval=1.0, wind=get_predicted_wind
):

    controller = IncrementalVesselController(
        config=config,
        reserve=reserve,
        disturbed=disturbed, wind=wind
    )

    controller.heading = initial_heading % 360.0

    result = simulate_controller(
        controller,
        sample_interval=sample_interval
    )

    result["summary"]["method"] = "MPC"

    result["summary"]["reference_speed_mps"] = None

    return result


# ============================================================
# 2. VALIDATE COMPLETED MISSION
# ============================================================

def mission_successful(summary, config):

    points = getattr(config, "mandatory_waypoints", ()) or (config.goal,)
    if len(points) > 1 or summary.get("waypoint_count", 0):
        try:
            arrivals = json.loads(summary["reached_waypoints_json"])
            if summary["waypoint_count"] != len(points) or summary["waypoint_index"] != len(points) or len(arrivals) != len(points):
                return False
            last_t = last_e = 0.0
            for i, (arrival, target) in enumerate(zip(arrivals, points)):
                t, e = arrival["time_s"], arrival["energy_wh"]
                error = math.dist(arrival["actual_position"], target)
                if not (arrival["index"] == i and tuple(arrival["position"]) == tuple(target)
                        and 0 <= error <= 2.0 + 1e-8
                        and math.isclose(error, arrival["error_m"], abs_tol=1e-8)
                        and last_t <= t <= summary["duration_s"]
                        and last_e <= e <= summary["total_energy_wh"]):
                    return False
                last_t, last_e = t, e
        except (KeyError, TypeError, ValueError, OverflowError):
            return False

    required_values = (
        summary["duration_s"],
        summary["total_energy_wh"],
        summary["goal_error_m"],
        summary["final_soc_percent"]
    )

    return (
        summary["status"] == "SUCCESS"
        and all(
            math.isfinite(v)
            for v in required_values
        )
        and 0 <= summary["duration_s"]
            <= config.deadline + 1e-8
        and 0 <= summary["total_energy_wh"]
            <= config.battery_capacity + 1e-8
        and 0 <= summary["goal_error_m"]
            <= 2.0 + 1e-8
        and 0 <= summary["final_soc_percent"]
            <= 100.0
    )


# ============================================================
# 3. PAIRWISE PERFORMANCE COMPARISON
# ============================================================

def compare_pair(reference, candidate, config):

    a = reference["summary"]
    b = candidate["summary"]

    result = {
        "reference_method": a["method"],
        "candidate_method": b["method"],
        "comparable": False,
        "energy_saved_wh": None,
        "energy_saving_percent": None,
        "additional_duration_min": None,
        "additional_distance_km": None,
        "soc_improvement_percentage_points": None,
        "peak_power_reduction_percent": None,
        "reason": ""
    }

    if not mission_successful(a, config):

        result["reason"] = (
            "Reference mission unsuccessful"
        )

        return result

    if not mission_successful(b, config):

        result["reason"] = (
            "Candidate mission unsuccessful"
        )

        return result

    energy_a = a["total_energy_wh"]
    energy_b = b["total_energy_wh"]

    result["comparable"] = True

    result["energy_saved_wh"] = (
        energy_a - energy_b
    )

    if energy_a > 0:

        result["energy_saving_percent"] = (
            100.0 * (energy_a - energy_b) / energy_a
        )

    result["additional_duration_min"] = (
        b["duration_min"] - a["duration_min"]
    )

    result["additional_distance_km"] = (
        b["distance_km"] - a["distance_km"]
    )

    result["soc_improvement_percentage_points"] = (
        b["final_soc_percent"]
        - a["final_soc_percent"]
    )

    if a["peak_power_w"] > 0:

        result["peak_power_reduction_percent"] = (
            100.0
            * (a["peak_power_w"] - b["peak_power_w"])
            / a["peak_power_w"]
        )

    return result


# ============================================================
# 4. COMPLETE THREE-STRATEGY COMPARISON
# ============================================================

def weather_snapshot(wind):
    if wind is get_predicted_wind:
        return {"mode": "SIMULATED"}
    if not isinstance(wind, WeatherProvider):
        raise ValueError("Report requires a reproducible weather provider")
    result = {"mode": wind.mode}
    if wind.mode == "LIVE":
        result.update(forecast_grid=wind.forecast.grid,
                      mission_start_timestamp=wind.forecast.mission_start_timestamp)
    elif wind.mode == "MANUAL":
        result.update(manual_speed=wind.manual_speed, manual_direction=wind.manual_direction)
    return result


def verify_weather_history(result, wind):
    for row in result["logger"].rows:
        expected = wind(row["x_m"], row["y_m"], row["time_s"])
        for key in ("wind_speed_mps", "wind_direction_deg"):
            if not math.isclose(row[key], expected[key], abs_tol=1e-7):
                raise ValueError("Recorded MPC weather mismatch: " + key)


def run_comparison(
    config,
    initial_heading=270.0,
    disturbed=False,
    reserve=300.0,
    conventional_speed=CONVENTIONAL_SPEED,
    sample_interval=1.0,
    executed_mpc=None, wind=get_predicted_wind
):

    if not math.isfinite(initial_heading):
        raise ValueError("Invalid initial heading")

    if (
        not math.isfinite(reserve)
        or not 0 <= reserve < config.deadline
    ):
        raise ValueError("Invalid planning reserve")

    initial_heading %= 360.0

    weather = weather_snapshot(wind)
    if isinstance(wind, WeatherProvider):
        wind.validate_mission(config)
    if executed_mpc is not None:
        verify_weather_history(executed_mpc, wind)

    print("Running conventional baseline...")

    conventional = solve_conventional_baseline(
        config=config,
        reference_speed=conventional_speed,
        initial_heading=initial_heading,
        disturbed=disturbed,
        sample_interval=sample_interval, wind=wind
    )

    print("Running optimized direct baseline...")

    optimized_direct = solve_optimized_direct_baseline(
        config=config,
        initial_heading=initial_heading,
        disturbed=disturbed,
        reserve=reserve,
        sample_interval=sample_interval, wind=wind
    )

    if executed_mpc is None:

        print("Running MPC simulation...")

        mpc = solve_mpc_mission(
            config=config,
            initial_heading=initial_heading,
            disturbed=disturbed,
            reserve=reserve,
            sample_interval=sample_interval, wind=wind
        )

        mpc_source = "STANDALONE_SIMULATION"

    else:

        print("Using recorded MPC mission...")

        mpc = executed_mpc

        mpc_source = "RECORDED_MISSION"

    results = {
        "A": conventional,
        "B": optimized_direct,
        "C": mpc
    }

    comparisons = {
        "A_vs_B": compare_pair(
            conventional,
            optimized_direct,
            config
        ),
        "A_vs_C": compare_pair(
            conventional,
            mpc,
            config
        ),
        "B_vs_C": compare_pair(
            optimized_direct,
            mpc,
            config
        )
    }

    return {
        "metadata": {
            "simulation_only": True,
            "weather": weather,
            "mission_config": asdict(config),
            "initial_heading_deg": initial_heading,
            "disturbed": disturbed,
            "planning_reserve_s": reserve,
            "conventional_speed_mps": conventional_speed,
            "sample_interval_s": sample_interval,
            "mpc_source": mpc_source
        },
        "results": results,
        "comparisons": comparisons
    }


# ============================================================
# 5. DISPLAY COMPARISON
# ============================================================

def print_comparison(comparison):

    print("\n" + "=" * 85)
    print("SAILWINT MISSION PERFORMANCE COMPARISON")
    print("=" * 85)

    print(
        f'{"Metric":25s}'
        f'{"Conventional":>18s}'
        f'{"Optimized direct":>20s}'
        f'{"MPC":>18s}'
    )

    print("-" * 85)

    metrics = (
        ("Status", "status"),
        ("Energy (Wh)", "total_energy_wh"),
        ("Propulsion (Wh)", "propulsion_energy_wh"),
        ("Auxiliary (Wh)", "auxiliary_energy_wh"),
        ("Duration (min)", "duration_min"),
        ("Distance (km)", "distance_km"),
        ("Average power (W)", "average_power_w"),
        ("Peak power (W)", "peak_power_w"),
        ("Energy per km", "energy_per_km"),
        ("Final SOC (%)", "final_soc_percent"),
        ("Goal error (m)", "goal_error_m"),
        ("Deadline margin (s)", "deadline_margin_s"),
        ("MPC solves", "mpc_solves")
    )

    for label, key in metrics:

        values = []

        for method in ("A", "B", "C"):

            value = (
                comparison["results"][method]
                ["summary"].get(key)
            )

            if isinstance(value, float):
                value = f"{value:.4f}"

            elif value is None:
                value = "N/A"

            else:
                value = str(value)

            values.append(value)

        print(
            f"{label:25s}"
            f"{values[0]:>18s}"
            f"{values[1]:>20s}"
            f"{values[2]:>18s}"
        )

    print("\nENERGY SAVINGS")
    print("-" * 85)

    for name, result in comparison["comparisons"].items():

        if not result["comparable"]:

            print(
                f"{name}: Not comparable "
                f"({result['reason']})"
            )

            continue

        saving = result["energy_saving_percent"]

        if saving is None:
            print(f"{name}: Percentage undefined")

        else:
            print(f"{name}: {saving:.4f}%")

    print("=" * 85)


# ============================================================
# 6. EXPORT RESULTS
# ============================================================

def save_comparison(comparison, directory):

    directory = Path(directory)

    directory.mkdir(
        parents=True,
        exist_ok=True
    )

    summaries = []

    for method, result in comparison["results"].items():

        result["logger"].save_csv(
            directory / f"mission_{method}.csv"
        )

        summaries.append({
            "strategy": method,
            **result["summary"]
        })

    with (directory / "waypoint_arrivals.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["strategy", "waypoint", "target_east_m", "target_north_m", "actual_east_m", "actual_north_m", "time_s", "energy_wh", "error_m"])
        for method, result in comparison["results"].items():
            for event in json.loads(result["summary"].get("reached_waypoints_json", "[]")):
                writer.writerow([method, event["index"]+1, *event["position"], *event["actual_position"], event["time_s"], event["energy_wh"], event["error_m"]])

    fields = list(dict.fromkeys(
        key
        for summary in summaries
        for key in summary
    ))

    with (directory / "mission_summary.csv").open(
        "w",
        newline="",
        encoding="utf-8"
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=fields
        )

        writer.writeheader()
        writer.writerows(summaries)

    pairwise = list(
        comparison["comparisons"].values()
    )

    with (directory / "energy_comparison.csv").open(
        "w",
        newline="",
        encoding="utf-8"
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(pairwise[0])
        )

        writer.writeheader()
        writer.writerows(pairwise)

    with (directory / "mission_metadata.json").open(
        "w",
        encoding="utf-8"
    ) as file:

        json.dump(
            comparison["metadata"],
            file,
            indent=4,
            allow_nan=False
        )

    return directory


# ============================================================
# 7. INDEPENDENT VALIDATION
# ============================================================

def run_tests():

    config = MissionConfig(
        goal=(4000.0, 3000.0)
    )

    comparison = run_comparison(config)

    print_comparison(comparison)

    # All three missions must complete successfully.

    for method, result in comparison["results"].items():

        summary = result["summary"]

        assert mission_successful(summary, config)

        assert math.isclose(
            summary["auxiliary_energy_wh"]
            + summary["propulsion_energy_wh"],
            summary["total_energy_wh"],
            rel_tol=1e-9
        )

        first = result["logger"].rows[0]

        assert first["x_m"] == config.start[0]
        assert first["y_m"] == config.start[1]
        assert first["heading_deg"] == 270.0
        assert first["soc_percent"] == 100.0
        assert first["time_s"] == 0.0

        print(
            f"Method {method} mission consistency: PASSED"
        )

    # Verify known conventional and direct baseline results.

    energy_a = (
        comparison["results"]["A"]
        ["summary"]["total_energy_wh"]
    )

    energy_b = (
        comparison["results"]["B"]
        ["summary"]["total_energy_wh"]
    )

    assert math.isclose(
        energy_a,
        399.4940562085967,
        rel_tol=1e-6
    )

    assert math.isclose(
        energy_b,
        177.22200706987806,
        rel_tol=1e-6
    )

    print("Baseline reproducibility: PASSED")

    # Verify savings calculations.

    for result in comparison["comparisons"].values():

        assert result["comparable"]

    expected_saving = (
        100.0 * (energy_a - energy_b) / energy_a
    )

    assert math.isclose(
        comparison["comparisons"]["A_vs_B"]
        ["energy_saving_percent"],
        expected_saving
    )

    print("Energy saving calculations: PASSED")

    # Verify failed missions are not compared.

    failed = {
        "summary": dict(
            comparison["results"]["C"]["summary"],
            status="FAILED"
        )
    }

    invalid_comparison = compare_pair(
        comparison["results"]["A"],
        failed,
        config
    )

    assert not invalid_comparison["comparable"]

    assert (
        invalid_comparison["energy_saving_percent"]
        is None
    )

    print("Failed mission exclusion: PASSED")

    # Verify zero-energy percentage handling.

    zero = {
        "summary": dict(
            comparison["results"]["A"]["summary"],
            total_energy_wh=0.0, waypoint_count=0
        )
    }

    zero_comparison = compare_pair(
        zero,
        zero,
        config
    )

    assert (
        zero_comparison["energy_saving_percent"]
        is None
    )

    print("Zero-energy division handling: PASSED")

    # Export all datasets.

    directory = save_comparison(
        comparison,
        "data/analysis_tests/comparison_5km"
    )

    print("Results saved:", directory)

    print("Comparison data export: PASSED")

    print("\nALL MISSION COMPARISON TESTS PASSED")


if __name__ == "__main__":
    run_tests()
