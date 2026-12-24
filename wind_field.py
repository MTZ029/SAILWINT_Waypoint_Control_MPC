
"""SAILWINT spatially varying wind environment."""

import math


# ============================================================
# 1. WIND FIELD PARAMETERS
# ============================================================

BASE_WIND_SPEED = 2.0       # m/s
WIND_AMPLITUDE = 12.0       # m/s
WIND_DIRECTION = 90.0       # degrees, wind-from

CENTER_X = 2000.0           # metres east
CENTER_Y = 1500.0           # metres north

SIGMA = 700.0               # metres


# ============================================================
# 2. SPATIAL WIND MODEL
# ============================================================

def get_wind(x, y, time_s=0.0):
    """Return local wind conditions.

    x: east position in metres
    y: north position in metres
    time_s: simulation time in seconds

    The current wind field is static.
    Time is reserved for future extensions.
    """

    distance_squared = (
        (x - CENTER_X)**2
        + (y - CENTER_Y)**2
    )

    gaussian = math.exp(
        -distance_squared / (2 * SIGMA**2)
    )

    wind_speed = (
        BASE_WIND_SPEED
        + WIND_AMPLITUDE * gaussian
    )

    return {
        "wind_speed_mps": wind_speed,
        "wind_direction_deg": WIND_DIRECTION
    }


# ============================================================
# 3. SAMPLE WIND ALONG A ROUTE SEGMENT
# ============================================================

def sample_segment_wind(
    start,
    end,
    number_of_samples=10
):
    """Sample wind at equally spaced segment midpoints."""

    if number_of_samples < 1:
        raise ValueError(
            "At least one sample is required"
        )

    dx = end[0] - start[0]
    dy = end[1] - start[1]

    distance = math.hypot(dx, dy)

    if distance <= 0:
        raise ValueError("Zero-length segment")

    sample_distance = (
        distance / number_of_samples
    )

    samples = []

    for i in range(number_of_samples):

        fraction = (
            (i + 0.5) / number_of_samples
        )

        x = start[0] + fraction * dx
        y = start[1] + fraction * dy

        wind = get_wind(x, y)

        samples.append({
            "x": x,
            "y": y,
            "distance": sample_distance,
            "wind_speed_mps":
                wind["wind_speed_mps"],
            "wind_direction_deg":
                wind["wind_direction_deg"]
        })

    return samples


# ============================================================
# 4. INDEPENDENT WIND FIELD TESTS
# ============================================================

if __name__ == "__main__":

    print("SAILWINT SPATIAL WIND FIELD")
    print("=" * 75)

    print("\nTEST 1: WIND AT DIFFERENT LOCATIONS")
    print("-" * 75)

    locations = [
        ("Start", 0, 0),
        ("Goal", 4000, 3000),
        ("Wind centre", 2000, 1500),
        ("North-first corner", 0, 3000),
        ("East-first corner", 4000, 0),
        ("Near wind centre", 2000, 2200)
    ]

    for name, x, y in locations:

        wind = get_wind(x, y)

        print(
            f"{name:22s} | "
            f"Position: ({x:4d}, {y:4d}) m | "
            f"Wind: "
            f"{wind['wind_speed_mps']:.3f} m/s"
        )

    print("\nTEST 2: WIND ALONG DIRECT ROUTE")
    print("-" * 75)

    samples = sample_segment_wind(
        (0, 0),
        (4000, 3000),
        number_of_samples=10
    )

    for i, sample in enumerate(samples, start=1):

        print(
            f"Sample {i:2d} | "
            f"X: {sample['x']:7.1f} m | "
            f"Y: {sample['y']:7.1f} m | "
            f"Wind: "
            f"{sample['wind_speed_mps']:6.3f} m/s"
        )

    print("\nTEST 3: NUMERICAL CONSISTENCY")
    print("-" * 75)

    centre = get_wind(CENTER_X, CENTER_Y)

    assert math.isclose(
        centre["wind_speed_mps"],
        BASE_WIND_SPEED + WIND_AMPLITUDE
    )

    assert math.isclose(
        sum(s["distance"] for s in samples),
        5000.0
    )

    for sample in samples:

        assert (
            BASE_WIND_SPEED
            <= sample["wind_speed_mps"]
            <= BASE_WIND_SPEED + WIND_AMPLITUDE
        )

    for i in range(len(samples) // 2):

        assert math.isclose(
            samples[i]["wind_speed_mps"],
            samples[-1-i]["wind_speed_mps"]
        )

    print("Maximum wind speed test: PASSED")
    print("Segment distance test: PASSED")
    print("Wind bounds test: PASSED")
    print("Wind symmetry test: PASSED")

    print("\nALL WIND FIELD TESTS COMPLETED")
