"""SAILWINT wind vector and temporal interpolation.

Simulation only.
"""

import math
from bisect import bisect_right


# ============================================================
# 1. WIND VECTOR CONVERSION
# ============================================================

def wind_to_vector(speed, direction):

    if not (
        math.isfinite(speed)
        and math.isfinite(direction)
        and speed >= 0
        and 0 <= direction <= 360
    ):
        raise ValueError("Invalid wind conditions")

    angle = math.radians(direction)

    north = -speed * math.cos(angle)
    east = -speed * math.sin(angle)

    return north, east


def vector_to_wind(north, east):

    if not (
        math.isfinite(north)
        and math.isfinite(east)
    ):
        raise ValueError("Invalid wind vector")

    speed = math.hypot(north, east)

    # Direction is undefined for calm wind.
    if speed < 1e-9:

        return {
            "wind_speed_mps": 0.0,
            "wind_direction_deg": 0.0,
            "direction_defined": False
        }

    direction = math.degrees(
        math.atan2(-east, -north)
    ) % 360

    return {
        "wind_speed_mps": speed,
        "wind_direction_deg": direction,
        "direction_defined": True
    }


# ============================================================
# 2. VECTOR INTERPOLATION
# ============================================================

def interpolate_vectors(first, second, fraction):

    if not 0 <= fraction <= 1:
        raise ValueError("Invalid interpolation fraction")

    north = (
        (1 - fraction) * first[0]
        + fraction * second[0]
    )

    east = (
        (1 - fraction) * first[1]
        + fraction * second[1]
    )

    return north, east


# ============================================================
# 3. TEMPORAL FORECAST PROVIDER
# ============================================================

class TemporalWindForecast:

    def __init__(self, forecast):

        samples = forecast["samples"]

        if len(samples) < 2:
            raise ValueError("Insufficient forecast samples")

        self.timestamps = tuple(
            float(s["timestamp"])
            for s in samples
        )

        if not all(
            math.isfinite(t)
            for t in self.timestamps
        ):
            raise ValueError("Invalid timestamps")

        if any(
            b <= a
            for a, b in zip(
                self.timestamps,
                self.timestamps[1:]
            )
        ):
            raise ValueError("Invalid forecast sequence")

        self.vectors = tuple(
            wind_to_vector(
                s["wind_speed_mps"],
                s["wind_direction_deg"]
            )
            for s in samples
        )

    def get_vector(self, timestamp):

        if not math.isfinite(timestamp):
            raise ValueError("Invalid query time")

        if not (
            self.timestamps[0]
            <= timestamp
            <= self.timestamps[-1]
        ):
            raise ValueError(
                "Requested time outside forecast coverage"
            )

        if timestamp == self.timestamps[-1]:
            return self.vectors[-1]

        index = bisect_right(
            self.timestamps,
            timestamp
        ) - 1

        t0 = self.timestamps[index]
        t1 = self.timestamps[index + 1]

        fraction = (
            (timestamp - t0) / (t1 - t0)
        )

        return interpolate_vectors(
            self.vectors[index],
            self.vectors[index + 1],
            fraction
        )

    def get_wind(self, timestamp):

        north, east = self.get_vector(timestamp)

        return vector_to_wind(north, east)


# ============================================================
# 4. INDEPENDENT TESTS
# ============================================================

def run_tests():

    print("SAILWINT WIND INTERPOLATION")
    print("=" * 60)

    # Test cardinal wind directions.

    north, east = wind_to_vector(5.0, 90.0)

    assert math.isclose(north, 0, abs_tol=1e-9)
    assert math.isclose(east, -5.0)

    print("Meteorological wind convention: PASSED")

    # Test conversion consistency.

    for direction in (0, 45, 90, 180, 270, 350):

        vector = wind_to_vector(5.0, direction)

        wind = vector_to_wind(*vector)

        assert math.isclose(
            wind["wind_speed_mps"], 5.0
        )

        error = (
            wind["wind_direction_deg"]
            - direction + 180
        ) % 360 - 180

        assert abs(error) < 1e-9

    print("Wind vector round-trip: PASSED")

    # Test interpolation across north.

    first = wind_to_vector(5.0, 350.0)
    second = wind_to_vector(5.0, 10.0)

    middle = vector_to_wind(
        *interpolate_vectors(first, second, 0.5)
    )

    error = (
        middle["wind_direction_deg"] + 180
    ) % 360 - 180

    assert abs(error) < 1e-9

    print("350/10 degree wraparound: PASSED")

    # Test opposite winds.

    middle = vector_to_wind(
        *interpolate_vectors(
            wind_to_vector(5.0, 0.0),
            wind_to_vector(5.0, 180.0),
            0.5
        )
    )

    assert middle["wind_speed_mps"] == 0
    assert not middle["direction_defined"]

    print("Calm wind handling: PASSED")

    # Test hourly forecast interpolation.

    forecast = {
        "samples": [
            {
                "timestamp": 0.0,
                "wind_speed_mps": 2.41,
                "wind_direction_deg": 228.0
            },
            {
                "timestamp": 3600.0,
                "wind_speed_mps": 2.69,
                "wind_direction_deg": 248.0
            }
        ]
    }

    provider = TemporalWindForecast(forecast)

    assert math.isclose(
        provider.get_wind(0)["wind_speed_mps"],
        2.41
    )

    assert math.isclose(
        provider.get_wind(3600)["wind_speed_mps"],
        2.69
    )

    print("Forecast endpoint consistency: PASSED")

    for minute in (0, 15, 30, 45, 60):

        wind = provider.get_wind(minute * 60)

        print(
            f"Minute {minute:2d} | "
            f"{wind['wind_speed_mps']:.4f} m/s | "
            f"FROM {wind['wind_direction_deg']:.2f} deg"
        )

    for timestamp in (-1, 3601):

        try:
            provider.get_wind(timestamp)

        except ValueError:
            pass

        else:
            raise AssertionError(
                "Out-of-range time was accepted"
            )

    print("Forecast coverage validation: PASSED")

    print("\nALL WIND INTERPOLATION TESTS PASSED")


if __name__ == "__main__":
    run_tests()
