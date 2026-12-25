"""SAILWINT automatic mission weather preparation.

Simulation only. No physical navigation authorization.
"""

import math
import os

from datetime import datetime, timezone

from forecast_grid import (
    fetch_forecast_grid,
    load_forecast_grid,
    save_forecast_grid
)

from weather_provider import create_weather_provider


DEFAULT_MARGIN = 1000.0
DEFAULT_GRID_SIZE = 3
MAX_FORECAST_AGE = 1800.0


# ============================================================
# 1. AUTOMATIC MISSION BOUNDARIES
# ============================================================

def calculate_mission_bounds(
    config,
    margin=DEFAULT_MARGIN
):

    if not math.isfinite(margin) or margin <= 0:
        raise ValueError("Invalid forecast margin")

    points = (
        (config.start,)
        + config.mandatory_waypoints
    )

    xs = [p[0] for p in points]
    ys = [p[1] for p in points]

    return {
        "x_min": min(xs) - margin,
        "x_max": max(xs) + margin,
        "y_min": min(ys) - margin,
        "y_max": max(ys) + margin
    }


# ============================================================
# 2. FORECAST FRESHNESS VALIDATION
# ============================================================

def validate_forecast_freshness(
    grid,
    now_timestamp,
    max_age=MAX_FORECAST_AGE
):

    if not math.isfinite(now_timestamp):
        raise ValueError("Invalid current timestamp")

    if not math.isfinite(max_age) or max_age <= 0:
        raise ValueError("Invalid maximum forecast age")

    timestamps = [
        grid["created_at"]
    ]

    timestamps.extend(
        p["forecast"]["received_at"]
        for p in grid["points"]
    )

    for timestamp in timestamps:

        received = datetime.fromisoformat(
            timestamp
        )

        if received.tzinfo is None:
            raise ValueError(
                "Forecast timestamp must include timezone"
            )

        age = (
            now_timestamp
            - received.timestamp()
        )

        if not 0 <= age <= max_age:
            raise ValueError(
                f"Forecast freshness check failed: "
                f"age={age:.1f} seconds"
            )


# ============================================================
# 3. AUTOMATIC WEATHER PREPARATION
# ============================================================

def prepare_mission_weather(
    config,
    origin_latitude,
    origin_longitude,
    margin=DEFAULT_MARGIN,
    grid_size=DEFAULT_GRID_SIZE,
    cache_filename=None,
    fetcher=fetch_forecast_grid
):

    mode = os.getenv(
        "SAILWINT_WIND_MODE",
        "SIMULATED"
    ).strip().upper()

    # --------------------------------------------------------
    # SIMULATED AND MANUAL REQUIRE NO API REQUESTS
    # --------------------------------------------------------

    if mode != "LIVE":

        provider = create_weather_provider()

        provider.validate_mission(config)

        return {
            "provider": provider,
            "mode": provider.mode,
            "forecast_grid": None,
            "mission_start_timestamp": None,
            "bounds": None
        }

    # --------------------------------------------------------
    # LIVE WEATHER: DETERMINE REQUIRED AREA
    # --------------------------------------------------------

    bounds = calculate_mission_bounds(
        config,
        margin=margin
    )

    print("Preparing LIVE mission weather")
    print("Forecast boundaries:", bounds)

    # --------------------------------------------------------
    # FETCH WEATHER FOR THE ENTIRE MISSION
    # --------------------------------------------------------

    grid = fetcher(
        origin_latitude=origin_latitude,
        origin_longitude=origin_longitude,
        grid_size=grid_size,
        **bounds
    )

    # Set mission epoch after acquisition is complete.

    start_timestamp = datetime.now(
        timezone.utc
    ).timestamp()

    validate_forecast_freshness(
        grid,
        start_timestamp
    )

    provider = create_weather_provider(
        forecast_grid=grid,
        mission_start_timestamp=start_timestamp
    )

    provider.validate_mission(config)

    # Validate the padded area, not only mandatory points.

    for x in (bounds["x_min"], bounds["x_max"]):

        for y in (bounds["y_min"], bounds["y_max"]):

            provider(x, y, 0.0)
            provider(x, y, config.deadline)

    # --------------------------------------------------------
    # SAVE WEATHER FOR REPRODUCIBLE ANALYSIS
    # --------------------------------------------------------

    if cache_filename is not None:

        path = save_forecast_grid(
            grid,
            cache_filename
        )

        print("Mission weather saved:", path)

    return {
        "provider": provider,
        "mode": provider.mode,
        "forecast_grid": grid,
        "mission_start_timestamp": start_timestamp,
        "bounds": bounds
    }


# ============================================================
# 4. INDEPENDENT TESTS
# ============================================================

def run_tests():

    from mission_planner import MissionConfig
    from unittest.mock import patch

    print("SAILWINT MISSION WEATHER MANAGER")
    print("=" * 70)

    config = MissionConfig(
        start=(0.0, 0.0),
        goal=(600.0, 600.0),
        mandatory_waypoints=(
            (200.0, 0.0),
            (200.0, 400.0),
            (600.0, 600.0)
        )
    )

    bounds = calculate_mission_bounds(config)

    assert bounds == {
        "x_min": -1000.0,
        "x_max": 1600.0,
        "y_min": -1000.0,
        "y_max": 1600.0
    }

    print("Multi-waypoint boundaries: PASSED")

    straight = MissionConfig(
        goal=(1000.0, 0.0)
    )

    bounds = calculate_mission_bounds(straight)

    assert bounds["y_min"] == -1000.0
    assert bounds["y_max"] == 1000.0

    print("Straight-line mission boundaries: PASSED")

    negative = MissionConfig(
        goal=(-1000.0, -500.0)
    )

    bounds = calculate_mission_bounds(negative)

    assert bounds["x_min"] == -2000.0
    assert bounds["y_min"] == -1500.0

    print("Negative-coordinate boundaries: PASSED")

    # --------------------------------------------------------
    # VERIFY OFFLINE MODES DO NOT CONTACT API
    # --------------------------------------------------------

    def forbidden_fetch(**kwargs):

        raise AssertionError(
            "Unexpected API request"
        )

    for mode in ("SIMULATED", "MANUAL"):

        with patch.dict(os.environ, {
            "SAILWINT_WIND_MODE": mode
        }):

            result = prepare_mission_weather(
                config,
                origin_latitude=54.18,
                origin_longitude=12.09,
                fetcher=forbidden_fetch
            )

            assert result["mode"] == mode
            assert result["forecast_grid"] is None

        print(f"{mode} offline preparation: PASSED")

    # --------------------------------------------------------
    # FRESHNESS TEST USING EXISTING CACHE
    # --------------------------------------------------------

    cached = load_forecast_grid(
        "data/weather/forecast_grid_test.json"
    )

    acquisition_time = datetime.fromisoformat(
        cached["created_at"]
    ).timestamp()

    validate_forecast_freshness(
        cached,
        acquisition_time + 1
    )

    print("Fresh forecast acceptance: PASSED")

    try:

        validate_forecast_freshness(
            cached,
            acquisition_time + MAX_FORECAST_AGE + 1
        )

    except ValueError:

        print("Expired forecast rejection: PASSED")

    else:

        raise AssertionError(
            "Expired forecast accepted"
        )

    # --------------------------------------------------------
    # REAL API ACQUISITION
    # --------------------------------------------------------

    print("\nAUTOMATIC LIVE WEATHER ACQUISITION")
    print("-" * 70)

    with patch.dict(os.environ, {
        "SAILWINT_WIND_MODE": "LIVE"
    }):

        result = prepare_mission_weather(
            config=config,
            origin_latitude=54.18,
            origin_longitude=12.09,
            cache_filename=(
                "data/weather/mission_weather_test.json"
            )
        )

    provider = result["provider"]

    assert result["mode"] == "LIVE"

    assert len(
        result["forecast_grid"]["points"]
    ) == 9

    print("\nAutomatic LIVE preparation: PASSED")
    print("Mission deadline coverage: PASSED")
    print("Padded geographical coverage: PASSED")

    print("\nMANDATORY WAYPOINT WEATHER")
    print("-" * 70)

    points = (
        (config.start,)
        + config.mandatory_waypoints
    )

    for index, (x, y) in enumerate(points):

        wind = provider(
            x, y, index * 600.0
        )

        print(
            f"Point {index} | "
            f"x={x:.1f} m | y={y:.1f} m | "
            f"{wind['wind_speed_mps']:.3f} m/s | "
            f"FROM "
            f"{wind['wind_direction_deg']:.2f} deg"
        )

    print("\nALL MISSION WEATHER MANAGER TESTS PASSED")


if __name__ == "__main__":
    run_tests()
