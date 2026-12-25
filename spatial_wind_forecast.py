"""SAILWINT spatial and temporal wind forecast.

Simulation only. Interpolated weather model data.
"""

import math

from bisect import bisect_right
from datetime import datetime, timezone

from forecast_grid import load_forecast_grid

from wind_interpolation import (
    TemporalWindForecast,
    interpolate_vectors,
    vector_to_wind
)


# ============================================================
# 1. SPATIAL AND TEMPORAL WIND PROVIDER
# ============================================================

class SpatialWindForecast:

    def __init__(self, grid, mission_start_timestamp):

        if not math.isfinite(mission_start_timestamp):
            raise ValueError("Invalid mission start time")

        self.grid = grid
        self.mission_start_timestamp = mission_start_timestamp

        self.xs = sorted({
            p["x_m"] for p in grid["points"]
        })

        self.ys = sorted({
            p["y_m"] for p in grid["points"]
        })

        if len(self.xs) < 2 or len(self.ys) < 2:
            raise ValueError("Insufficient grid dimensions")

        self.providers = {}

        for point in grid["points"]:

            key = (
                point["x_m"],
                point["y_m"]
            )

            if key in self.providers:
                raise ValueError("Duplicate grid point")

            self.providers[key] = TemporalWindForecast(
                point["forecast"]
            )

        expected = {
            (x, y)
            for x in self.xs
            for y in self.ys
        }

        if set(self.providers) != expected:
            raise ValueError("Incomplete forecast grid")

        first = next(iter(self.providers.values()))

        self.start_timestamp = first.timestamps[0]
        self.end_timestamp = first.timestamps[-1]

        for provider in self.providers.values():

            if provider.timestamps != first.timestamps:
                raise ValueError(
                    "Inconsistent forecast timestamps"
                )

        if not (
            self.start_timestamp
            <= mission_start_timestamp
            <= self.end_timestamp
        ):
            raise ValueError(
                "Mission start outside forecast coverage"
            )

    # --------------------------------------------------------
    # Find surrounding grid coordinates
    # --------------------------------------------------------

    @staticmethod
    def find_interval(values, position):

        if not math.isfinite(position):
            raise ValueError("Invalid spatial coordinate")

        if not values[0] <= position <= values[-1]:
            raise ValueError(
                "Position outside forecast grid"
            )

        index = bisect_right(values, position) - 1

        index = min(index, len(values) - 2)

        lower = values[index]
        upper = values[index + 1]

        fraction = (
            (position - lower)
            / (upper - lower)
        )

        return lower, upper, fraction

    # --------------------------------------------------------
    # Retrieve interpolated wind vector
    # --------------------------------------------------------

    def get_vector(self, x, y, time_s):

        if not math.isfinite(time_s) or time_s < 0:
            raise ValueError("Invalid mission time")

        timestamp = (
            self.mission_start_timestamp + time_s
        )

        x0, x1, u = self.find_interval(self.xs, x)
        y0, y1, v = self.find_interval(self.ys, y)

        southwest = self.providers[
            (x0, y0)
        ].get_vector(timestamp)

        southeast = self.providers[
            (x1, y0)
        ].get_vector(timestamp)

        northwest = self.providers[
            (x0, y1)
        ].get_vector(timestamp)

        northeast = self.providers[
            (x1, y1)
        ].get_vector(timestamp)

        south = interpolate_vectors(
            southwest, southeast, u
        )

        north = interpolate_vectors(
            northwest, northeast, u
        )

        return interpolate_vectors(
            south, north, v
        )

    # --------------------------------------------------------
    # MPC-compatible wind interface
    # --------------------------------------------------------

    def get_wind(self, x, y, time_s):

        north, east = self.get_vector(
            x, y, time_s
        )

        return vector_to_wind(north, east)

    def __call__(self, x, y, time_s):

        return self.get_wind(x, y, time_s)


# ============================================================
# 2. DETERMINISTIC MATHEMATICAL TESTS
# ============================================================

def test_bilinear_interpolation():

    points = []

    for y in (0.0, 100.0):

        for x in (0.0, 100.0):

            speed = 2.0 + x / 100 + y / 100

            points.append({
                "x_m": x,
                "y_m": y,
                "forecast": {
                    "samples": [
                        {
                            "timestamp": 0.0,
                            "wind_speed_mps": speed,
                            "wind_direction_deg": 90.0
                        },
                        {
                            "timestamp": 3600.0,
                            "wind_speed_mps": speed + 2.0,
                            "wind_direction_deg": 90.0
                        }
                    ]
                }
            })

    provider = SpatialWindForecast(
        {"points": points},
        mission_start_timestamp=0.0
    )

    wind = provider(50.0, 50.0, 0.0)

    assert math.isclose(
        wind["wind_speed_mps"], 3.0
    )

    print("Bilinear spatial interpolation: PASSED")

    wind = provider(50.0, 50.0, 1800.0)

    assert math.isclose(
        wind["wind_speed_mps"], 4.0
    )

    assert math.isclose(
        wind["wind_direction_deg"], 90.0
    )

    print("Combined spatial-temporal interpolation: PASSED")

    wind = provider(100.0, 100.0, 3600.0)

    assert math.isclose(
        wind["wind_speed_mps"], 6.0
    )

    print("Maximum grid and time boundaries: PASSED")

    for query in (
        (-1.0, 50.0, 0.0),
        (50.0, 101.0, 0.0),
        (50.0, 50.0, -1.0),
        (50.0, 50.0, 3601.0)
    ):

        try:
            provider(*query)

        except ValueError:
            pass

        else:
            raise AssertionError(
                "Out-of-coverage query accepted"
            )

    print("Spatial and temporal coverage validation: PASSED")


# ============================================================
# 3. REAL CACHED WEATHER TESTS
# ============================================================

def run_tests():

    print("SAILWINT SPATIAL WIND FORECAST")
    print("=" * 65)

    test_bilinear_interpolation()

    grid = load_forecast_grid(
        "data/weather/forecast_grid_test.json"
    )

    # Use the saved acquisition time for reproducibility.

    start = datetime.fromisoformat(
        grid["created_at"]
    ).timestamp()

    provider = SpatialWindForecast(
        grid,
        mission_start_timestamp=start
    )

    print("\nCached weather grid loading: PASSED")

    for point in grid["points"]:

        x = point["x_m"]
        y = point["y_m"]

        expected = TemporalWindForecast(
            point["forecast"]
        ).get_vector(start)

        actual = provider.get_vector(x, y, 0.0)

        assert all(
            math.isclose(a, b, abs_tol=1e-9)
            for a, b in zip(actual, expected)
        )

    print("All nine forecast node consistency tests: PASSED")

    print("\nWIND ALONG EXAMPLE MISSION")
    print("-" * 65)

    for x, y, time_s in (
        (0.0, 0.0, 0.0),
        (1000.0, 750.0, 1800.0),
        (2000.0, 1500.0, 3600.0),
        (3000.0, 2250.0, 5400.0),
        (4000.0, 3000.0, 7200.0)
    ):

        wind = provider(x, y, time_s)

        print(
            f"x={x:7.1f} m | "
            f"y={y:7.1f} m | "
            f"t={time_s / 60:6.1f} min | "
            f"{wind['wind_speed_mps']:.3f} m/s | "
            f"FROM {wind['wind_direction_deg']:.2f} deg"
        )

    print("\nReal cached forecast interpolation: PASSED")
    print("MPC-compatible callable interface: PASSED")

    print("\nALL SPATIAL WIND FORECAST TESTS PASSED")


if __name__ == "__main__":
    run_tests()
