"""SAILWINT hourly weather forecast acquisition.

Simulation only. Weather model data, not sensor measurements.
"""

import json
import math
from datetime import datetime, timezone
from urllib.parse import urlencode
from urllib.request import urlopen


API_URL = "https://api.open-meteo.com/v1/forecast"


def fetch_forecast(latitude, longitude):

    if not (
        math.isfinite(latitude)
        and math.isfinite(longitude)
        and -90 <= latitude <= 90
        and -180 <= longitude <= 180
    ):
        raise ValueError("Invalid GPS coordinates")

    query = urlencode({
        "latitude": latitude,
        "longitude": longitude,
        "hourly": "wind_speed_10m,wind_direction_10m",
        "wind_speed_unit": "ms",
        "timezone": "GMT",
        "forecast_days": 2
    })

    with urlopen(
        API_URL + "?" + query,
        timeout=15
    ) as response:

        raw = json.load(response)

    hourly = raw["hourly"]
    units = raw["hourly_units"]

    if units["wind_speed_10m"] != "m/s":
        raise ValueError("Unexpected wind speed unit")

    times = hourly["time"]
    speeds = hourly["wind_speed_10m"]
    directions = hourly["wind_direction_10m"]

    if not (
        len(times) == len(speeds) == len(directions)
        and len(times) >= 2
    ):
        raise ValueError("Incomplete forecast data")

    samples = []

    for timestamp, speed, direction in zip(
        times, speeds, directions
    ):

        if speed is None or direction is None:
            raise ValueError("Missing forecast value")

        if not (
            math.isfinite(speed)
            and math.isfinite(direction)
            and speed >= 0
            and 0 <= direction <= 360
        ):
            raise ValueError("Invalid forecast value")

        utc_time = datetime.fromisoformat(timestamp)

        if utc_time.tzinfo is None:
            utc_time = utc_time.replace(
                tzinfo=timezone.utc
            )

        samples.append({
            "timestamp": utc_time.timestamp(),
            "time_utc": utc_time.isoformat(),
            "wind_speed_mps": speed,
            "wind_direction_deg": direction % 360
        })

    if any(
        b["timestamp"] <= a["timestamp"]
        for a, b in zip(samples, samples[1:])
    ):
        raise ValueError("Invalid forecast time sequence")

    return {
        "source": "OPEN_METEO",
        "simulation_only": True,
        "requested_latitude": latitude,
        "requested_longitude": longitude,
        "model_latitude": raw["latitude"],
        "model_longitude": raw["longitude"],
        "received_at": datetime.now(
            timezone.utc
        ).isoformat(),
        "samples": samples
    }


def run_tests():

    print("SAILWINT PREDICTIVE WEATHER API")
    print("=" * 65)

    forecast = fetch_forecast(54.19, 12.10)

    print("Source:", forecast["source"])
    print("Received:", forecast["received_at"])

    print(
        "Model coordinates:",
        forecast["model_latitude"],
        forecast["model_longitude"]
    )

    print("Forecast samples:", len(forecast["samples"]))

    now = datetime.now(timezone.utc).timestamp()

    future = [
        sample for sample in forecast["samples"]
        if sample["timestamp"] >= now
    ]

    assert len(future) >= 3

    print("\nUPCOMING WIND FORECAST")
    print("-" * 65)

    for sample in future[:12]:

        print(
            f"{sample['time_utc']} | "
            f"{sample['wind_speed_mps']:.2f} m/s | "
            f"FROM {sample['wind_direction_deg']:.1f} deg"
        )

    print("\nForecast retrieval: PASSED")
    print("Wind speed validation: PASSED")
    print("Wind direction validation: PASSED")
    print("UTC timestamp validation: PASSED")

    print("\nALL FORECAST API TESTS PASSED")


if __name__ == "__main__":
    run_tests()
