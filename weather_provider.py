"""SAILWINT unified mission weather provider.

Simulation only. Supports LIVE, SIMULATED and MANUAL weather.
"""

import os
import math

from datetime import datetime

from predictive_wind_field import get_predicted_wind
from spatial_wind_forecast import SpatialWindForecast
from forecast_grid import load_forecast_grid


SUPPORTED_MODES = (
    "LIVE",
    "SIMULATED",
    "MANUAL"
)


# ============================================================
# 1. UNIFIED WEATHER PROVIDER
# ============================================================

class WeatherProvider:

    def __init__(
        self,
        mode="SIMULATED",
        forecast_grid=None,
        mission_start_timestamp=None,
        manual_speed=6.33,
        manual_direction=291.0
    ):

        self.mode = mode.strip().upper()

        if self.mode not in SUPPORTED_MODES:
            raise ValueError(
                f"Unsupported weather mode: {self.mode}"
            )

        self.forecast = None
        self.manual_speed = None
        self.manual_direction = None

        # ----------------------------------------------------
        # LIVE: Frozen API forecast
        # ----------------------------------------------------

        if self.mode == "LIVE":

            if forecast_grid is None:
                raise ValueError(
                    "LIVE mode requires a forecast grid"
                )

            if mission_start_timestamp is None:
                raise ValueError(
                    "LIVE mode requires a mission start time"
                )

            self.forecast = SpatialWindForecast(
                forecast_grid,
                mission_start_timestamp
            )

        # ----------------------------------------------------
        # MANUAL: Constant wind conditions
        # ----------------------------------------------------

        elif self.mode == "MANUAL":

            if not (
                math.isfinite(manual_speed)
                and manual_speed >= 0
            ):
                raise ValueError("Invalid manual wind speed")

            if not (
                math.isfinite(manual_direction)
                and 0 <= manual_direction <= 360
            ):
                raise ValueError("Invalid manual wind direction")

            self.manual_speed = manual_speed
            self.manual_direction = manual_direction % 360

    # ========================================================
    # 2. COMMON WIND INTERFACE
    # ========================================================

    def get_wind(self, x, y, time_s):

        if not all(
            math.isfinite(v)
            for v in (x, y, time_s)
        ):
            raise ValueError("Invalid weather query")

        if time_s < 0:
            raise ValueError("Negative mission time")

        if self.mode == "LIVE":

            wind = self.forecast(x, y, time_s)

        elif self.mode == "SIMULATED":

            wind = get_predicted_wind(
                x, y, time_s
            )

        else:

            wind = {
                "wind_speed_mps": self.manual_speed,
                "wind_direction_deg": self.manual_direction
            }

        return {
            **wind,
            "weather_mode": self.mode,
            "simulation_only": True
        }

    def __call__(self, x, y, time_s):

        return self.get_wind(x, y, time_s)

    # ========================================================
    # 3. MISSION COVERAGE VALIDATION
    # ========================================================

    def validate_mission(self, config):

        if self.mode != "LIVE":
            return

        end_timestamp = (
            self.forecast.mission_start_timestamp
            + config.deadline
        )

        if end_timestamp > self.forecast.end_timestamp:
            raise ValueError(
                "Forecast does not cover mission deadline"
            )

        points = (
            (config.start,)
            + config.mandatory_waypoints
        )

        for x, y in points:

            self.forecast.find_interval(
                self.forecast.xs, x
            )

            self.forecast.find_interval(
                self.forecast.ys, y
            )


# ============================================================
# 4. ENVIRONMENT-BASED CONFIGURATION
# ============================================================

def create_weather_provider(
    forecast_grid=None,
    mission_start_timestamp=None
):

    mode = os.getenv(
        "SAILWINT_WIND_MODE",
        "SIMULATED"
    ).strip().upper()

    options = {
        "mode": mode,
        "forecast_grid": forecast_grid,
        "mission_start_timestamp": mission_start_timestamp
    }

    if mode == "MANUAL":

        options["manual_speed"] = float(
            os.getenv("SAILWINT_WIND_SPEED", "6.33")
        )

        options["manual_direction"] = float(
            os.getenv("SAILWINT_WIND_DIRECTION", "291")
        )

    return WeatherProvider(**options)


# ============================================================
# 5. INDEPENDENT TESTS
# ============================================================

def run_tests():

    from mission_planner import MissionConfig
    from unittest.mock import patch

    print("SAILWINT UNIFIED WEATHER PROVIDER")
    print("=" * 65)

    # --------------------------------------------------------
    # SIMULATED MODE
    # --------------------------------------------------------

    simulated = WeatherProvider(
        mode="SIMULATED"
    )

    for x, y, t in (
        (0, 0, 0),
        (2000, 1500, 1800),
        (4000, 3000, 3600)
    ):

        expected = get_predicted_wind(x, y, t)
        actual = simulated(x, y, t)

        assert actual["wind_speed_mps"] == (
            expected["wind_speed_mps"]
        )

        assert actual["wind_direction_deg"] == (
            expected["wind_direction_deg"]
        )

    print("SIMULATED mode compatibility: PASSED")

    # --------------------------------------------------------
    # MANUAL MODE
    # --------------------------------------------------------

    manual = WeatherProvider(
        mode="MANUAL",
        manual_speed=8.0,
        manual_direction=270.0
    )

    for x, y, t in (
        (0, 0, 0),
        (1000, 500, 1800),
        (4000, 3000, 7200)
    ):

        wind = manual(x, y, t)

        assert wind["wind_speed_mps"] == 8.0
        assert wind["wind_direction_deg"] == 270.0

    print("MANUAL constant wind mode: PASSED")

    # --------------------------------------------------------
    # LIVE MODE
    # --------------------------------------------------------

    grid = load_forecast_grid(
        "data/weather/forecast_grid_test.json"
    )

    start = datetime.fromisoformat(
        grid["created_at"]
    ).timestamp()

    live = WeatherProvider(
        mode="LIVE",
        forecast_grid=grid,
        mission_start_timestamp=start
    )

    config = MissionConfig()

    live.validate_mission(config)

    print("LIVE mission coverage validation: PASSED")

    expected = SpatialWindForecast(grid, start)

    for x, y, t in (
        (0, 0, 0),
        (2000, 1500, 3600),
        (4000, 3000, 7200)
    ):

        actual = live(x, y, t)
        reference = expected(x, y, t)

        assert actual["wind_speed_mps"] == (
            reference["wind_speed_mps"]
        )

        assert actual["wind_direction_deg"] == (
            reference["wind_direction_deg"]
        )

    print("LIVE forecast consistency: PASSED")

    # --------------------------------------------------------
    # INVALID CONFIGURATION TESTS
    # --------------------------------------------------------

    invalid_options = (
        {"mode": "UNKNOWN"},
        {"mode": "LIVE"},
        {"mode": "MANUAL", "manual_speed": -1},
        {"mode": "MANUAL", "manual_direction": 400},
        {"mode": "MANUAL", "manual_speed": float("nan")}
    )

    for options in invalid_options:

        try:
            WeatherProvider(**options)

        except ValueError:
            pass

        else:
            raise AssertionError(
                f"Invalid configuration accepted: {options}"
            )

    print("Invalid weather configuration rejection: PASSED")

    # --------------------------------------------------------
    # OUT-OF-COVERAGE MISSION
    # --------------------------------------------------------

    try:

        live.validate_mission(
            MissionConfig(goal=(6000.0, 0.0))
        )

    except ValueError:
        pass

    else:
        raise AssertionError(
            "Out-of-coverage mission accepted"
        )

    print("Out-of-coverage mission rejection: PASSED")

    # --------------------------------------------------------
    # ENVIRONMENT CONFIGURATION
    # --------------------------------------------------------

    with patch.dict(os.environ, {
        "SAILWINT_WIND_MODE": "MANUAL",
        "SAILWINT_WIND_SPEED": "5.5",
        "SAILWINT_WIND_DIRECTION": "180"
    }):

        provider = create_weather_provider()

        wind = provider(0, 0, 0)

        assert wind["wind_speed_mps"] == 5.5
        assert wind["wind_direction_deg"] == 180.0

    print("Environment-based configuration: PASSED")

    # --------------------------------------------------------
    # NO SILENT FALLBACK
    # --------------------------------------------------------

    with patch.dict(os.environ, {
        "SAILWINT_WIND_MODE": "LIVE"
    }):

        try:
            create_weather_provider()

        except ValueError:
            pass

        else:
            raise AssertionError(
                "LIVE mode silently accepted missing forecast"
            )

    print("Missing LIVE forecast rejection: PASSED")

    # --------------------------------------------------------
    # COMPARE ALL THREE MODES
    # --------------------------------------------------------

    print("\nWEATHER MODE COMPARISON")
    print("-" * 65)

    for provider in (simulated, manual, live):

        wind = provider(0, 0, 0)

        print(
            f"{provider.mode:10s} | "
            f"{wind['wind_speed_mps']:.3f} m/s | "
            f"FROM {wind['wind_direction_deg']:.2f} deg"
        )

    print("\nALL UNIFIED WEATHER PROVIDER TESTS PASSED")


if __name__ == "__main__":
    run_tests()
