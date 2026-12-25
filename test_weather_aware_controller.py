"""SAILWINT weather-aware MPC integration test.

Simulation only. Uses a frozen Open-Meteo forecast.
"""

import math
from datetime import datetime

from forecast_grid import load_forecast_grid
from spatial_wind_forecast import SpatialWindForecast
from mission_planner import MissionConfig
from incremental_vessel_controller import (
    IncrementalVesselController
)


def run_tests():

    print("SAILWINT WEATHER-AWARE MPC")
    print("=" * 70)

    # ========================================================
    # 1. LOAD THE FROZEN WEATHER DATASET
    # ========================================================

    grid = load_forecast_grid(
        "data/weather/forecast_grid_test.json"
    )

    start_timestamp = datetime.fromisoformat(
        grid["created_at"]
    ).timestamp()

    weather = SpatialWindForecast(
        grid,
        mission_start_timestamp=start_timestamp
    )

    print("Cached Open-Meteo forecast: LOADED")

    # ========================================================
    # 2. CONFIGURE MULTI-WAYPOINT MISSION
    # ========================================================

    config = MissionConfig(
        start=(0.0, 0.0),
        goal=(600.0, 600.0),
        mandatory_waypoints=(
            (200.0, 0.0),
            (200.0, 400.0),
            (600.0, 600.0)
        ),
        deadline=7200.0
    )

    assert (
        start_timestamp + config.deadline
        <= weather.end_timestamp
    )

    print("Mission forecast coverage: PASSED")

    # ========================================================
    # 3. MONITOR WEATHER PROVIDER USAGE
    # ========================================================

    calls = 0

    def monitored_weather(x, y, time_s):

        nonlocal calls

        calls += 1

        return weather(x, y, time_s)

    controller = IncrementalVesselController(
        config=config,
        reserve=300.0,
        disturbed=False,
        wind=monitored_weather
    )

    assert controller.planner.wind is monitored_weather

    print("Weather provider injection: PASSED")

    initial_wind = weather(
        *config.start, 0.0
    )

    print(
        f"Initial wind: "
        f"{initial_wind['wind_speed_mps']:.3f} m/s | "
        f"FROM "
        f"{initial_wind['wind_direction_deg']:.2f} deg"
    )

    # ========================================================
    # 4. START WEATHER-AWARE MPC
    # ========================================================

    state = controller.start_mission()

    assert state["status"] == "RUNNING", state

    assert calls > 0

    print("Weather-aware initial optimization: PASSED")
    print("Initial weather queries:", calls)

    print("\nINITIAL OPTIMIZED ROUTE")
    print("-" * 70)

    for segment in controller.segments:

        print(
            f"{segment['start']} -> "
            f"{segment['end']} | "
            f"{segment['speed']:.2f} m/s | "
            f"{segment['energy_wh']:.4f} Wh"
        )

    # ========================================================
    # 5. EXECUTE NONLINEAR VESSEL SIMULATION
    # ========================================================

    print("\nMISSION EXECUTION")
    print("-" * 70)

    next_print = 0.0
    directions = []

    while state["status"] == "RUNNING":

        previous_calls = calls

        state = controller.step()

        if state["status"] == "RUNNING":
            assert calls > previous_calls

        assert (
            0 <= state["thrust"] <= config.max_thrust
        )

        assert math.isfinite(state["energy_wh"])

        if state["time_s"] >= next_print:

            wind = weather(
                *state["position"],
                state["time_s"]
            )

            directions.append(
                wind["wind_direction_deg"]
            )

            print(
                f"t={state['time_s']/60:6.2f} min | "
                f"WP={state['waypoint_index']}/"
                f"{state['waypoint_count']} | "
                f"Wind="
                f"{wind['wind_speed_mps']:.3f} m/s | "
                f"FROM "
                f"{wind['wind_direction_deg']:.2f} deg | "
                f"E={state['energy_wh']:.3f} Wh"
            )

            next_print += 300.0

    # ========================================================
    # 6. VALIDATE FINAL MISSION
    # ========================================================

    assert state["status"] == "SUCCESS", state

    assert state["waypoint_index"] == 3

    assert state["goal_error_m"] <= 2.0

    assert state["time_s"] <= config.deadline

    assert state["energy_wh"] <= config.battery_capacity

    assert state["solves"] >= 2

    assert len(directions) >= 2

    direction_change = max(
        abs((d - directions[0] + 180) % 360 - 180)
        for d in directions
    )

    assert direction_change > 0.01

    print("\nFINAL MISSION RESULTS")
    print("=" * 70)

    print("Status:", state["status"])
    print("Waypoints reached:", state["waypoint_index"])
    print("Duration (min):", state["time_s"] / 60)
    print("Distance (m):", state["distance_m"])
    print("Energy (Wh):", state["energy_wh"])
    print("Battery SOC (%):", state["soc"])
    print("Goal error (m):", state["goal_error_m"])
    print("MPC solves:", state["solves"])
    print("Weather queries:", calls)
    print("Wind direction change (deg):", direction_change)

    print("\nMANDATORY WAYPOINT ARRIVALS")
    print("-" * 70)

    for item in state["reached_waypoints"]:

        print(
            f"WP {item['index'] + 1} | "
            f"t={item['time_s']/60:.3f} min | "
            f"Energy={item['energy_wh']:.4f} Wh | "
            f"Error={item['error_m']:.3f} m"
        )

    print("\nWeather-aware route planning: PASSED")
    print("Weather-aware vessel dynamics: PASSED")
    print("Variable wind direction: PASSED")
    print("Multi-waypoint navigation: PASSED")
    print("Repeated MPC optimization: PASSED")
    print("Mission constraints: PASSED")

    print("\nALL WEATHER-AWARE MPC TESTS PASSED")


if __name__ == "__main__":
    run_tests()
