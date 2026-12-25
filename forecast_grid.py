"""SAILWINT geographical weather forecast grid.

Simulation only. Weather model data, not sensor measurements.
"""

import math
import json

from pathlib import Path
from datetime import datetime, timezone

from forecast_api import fetch_forecast


EARTH_RADIUS = 6371000.0


# ============================================================
# 1. LOCAL POSITION TO GPS
# ============================================================

def local_to_gps(x, y, latitude, longitude):

    lat = latitude + math.degrees(
        y / EARTH_RADIUS
    )

    lon = longitude + math.degrees(
        x / (
            EARTH_RADIUS
            * math.cos(math.radians(latitude))
        )
    )

    return lat, lon


# ============================================================
# 2. GENERATE FORECAST GRID
# ============================================================

def generate_grid(
    x_min,
    x_max,
    y_min,
    y_max,
    grid_size=3
):

    if not all(
        math.isfinite(v)
        for v in (x_min, x_max, y_min, y_max)
    ):
        raise ValueError("Invalid grid boundaries")

    if x_min >= x_max or y_min >= y_max:
        raise ValueError("Invalid grid dimensions")

    if (
        not isinstance(grid_size, int)
        or not 2 <= grid_size <= 5
    ):
        raise ValueError("Invalid grid size")

    xs = [
        x_min + i * (x_max - x_min)
        / (grid_size - 1)
        for i in range(grid_size)
    ]

    ys = [
        y_min + i * (y_max - y_min)
        / (grid_size - 1)
        for i in range(grid_size)
    ]

    return [
        (x, y)
        for y in ys
        for x in xs
    ]


# ============================================================
# 3. RETRIEVE GEOGRAPHICAL FORECASTS
# ============================================================

def fetch_forecast_grid(
    origin_latitude,
    origin_longitude,
    x_min,
    x_max,
    y_min,
    y_max,
    grid_size=3
):

    if not (
        math.isfinite(origin_latitude)
        and math.isfinite(origin_longitude)
        and -89 < origin_latitude < 89
        and -180 <= origin_longitude <= 180
    ):
        raise ValueError("Invalid grid origin")

    points = generate_grid(
        x_min,
        x_max,
        y_min,
        y_max,
        grid_size
    )

    forecasts = []

    for index, (x, y) in enumerate(points):

        latitude, longitude = local_to_gps(
            x,
            y,
            origin_latitude,
            origin_longitude
        )

        print(
            f"Fetching point {index + 1}/{len(points)}"
            f" | x={x:.1f} m"
            f" | y={y:.1f} m"
            f" | GPS={latitude:.6f},"
            f"{longitude:.6f}"
        )

        forecast = fetch_forecast(
            latitude,
            longitude
        )

        forecasts.append({
            "x_m": x,
            "y_m": y,
            "latitude": latitude,
            "longitude": longitude,
            "forecast": forecast
        })

    # All locations must share the same forecast times.

    reference_times = [
        s["timestamp"]
        for s in forecasts[0]["forecast"]["samples"]
    ]

    for point in forecasts:

        times = [
            s["timestamp"]
            for s in point["forecast"]["samples"]
        ]

        if times != reference_times:
            raise ValueError(
                "Inconsistent forecast timestamps"
            )

    return {
        "source": "OPEN_METEO",
        "simulation_only": True,
        "created_at": datetime.now(
            timezone.utc
        ).isoformat(),
        "origin_latitude": origin_latitude,
        "origin_longitude": origin_longitude,
        "grid_size": grid_size,
        "x_min": x_min,
        "x_max": x_max,
        "y_min": y_min,
        "y_max": y_max,
        "points": forecasts
    }


# ============================================================
# 4. FORECAST CACHE
# ============================================================

def save_forecast_grid(grid, filename):

    path = Path(filename)

    path.parent.mkdir(
        parents=True,
        exist_ok=True
    )

    temporary = path.with_suffix(
        path.suffix + ".tmp"
    )

    with temporary.open(
        "w", encoding="utf-8"
    ) as file:

        json.dump(
            grid,
            file,
            indent=2,
            allow_nan=False
        )

    temporary.replace(path)

    return path


def load_forecast_grid(filename):

    with Path(filename).open(
        "r", encoding="utf-8"
    ) as file:

        return json.load(file)


# ============================================================
# 5. INDEPENDENT TESTS
# ============================================================

def run_tests():

    print("SAILWINT GEOGRAPHICAL FORECAST GRID")
    print("=" * 65)

    latitude, longitude = local_to_gps(
        0, 0, 54.18, 12.09
    )

    assert latitude == 54.18
    assert longitude == 12.09

    print("GPS origin conversion: PASSED")

    points = generate_grid(
        -1000, 5000,
        -1000, 4000,
        grid_size=3
    )

    assert len(points) == 9
    assert len(set(points)) == 9

    print("Grid generation: PASSED")

    grid = fetch_forecast_grid(
        origin_latitude=54.18,
        origin_longitude=12.09,
        x_min=-1000,
        x_max=5000,
        y_min=-1000,
        y_max=4000,
        grid_size=3
    )

    assert len(grid["points"]) == 9

    total_samples = sum(
        len(p["forecast"]["samples"])
        for p in grid["points"]
    )

    print("\nForecast locations:", len(grid["points"]))
    print("Total forecast samples:", total_samples)

    model_locations = {
        (
            p["forecast"]["model_latitude"],
            p["forecast"]["model_longitude"]
        )
        for p in grid["points"]
    }

    print(
        "Unique model coordinates:",
        len(model_locations)
    )

    print("\nMODEL GRID LOCATIONS")
    print("-" * 65)

    for index, point in enumerate(grid["points"]):

        forecast = point["forecast"]

        print(
            f"Point {index + 1}: "
            f"{forecast['model_latitude']:.6f}, "
            f"{forecast['model_longitude']:.6f}"
        )

    print("\nGeographical forecast retrieval: PASSED")
    print("Forecast timestamp consistency: PASSED")

    path = save_forecast_grid(
        grid,
        "data/weather/forecast_grid_test.json"
    )

    restored = load_forecast_grid(path)

    assert restored == grid

    print("Forecast cache export: PASSED")
    print("Forecast cache recovery: PASSED")
    print("Cache location:", path)

    print("\nALL FORECAST GRID TESTS PASSED")


if __name__ == "__main__":
    run_tests()
