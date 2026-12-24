
"""SAILWINT spatiotemporal wind prediction model."""

import math

from wind_field import (
    BASE_WIND_SPEED,
    WIND_AMPLITUDE,
    WIND_DIRECTION,
    CENTER_X,
    CENTER_Y,
    SIGMA
)


# ============================================================
# 1. WIND FIELD MOVEMENT PARAMETERS
# ============================================================

FIELD_VELOCITY_X = 0.20    # m/s east
FIELD_VELOCITY_Y = 0.10    # m/s north


# ============================================================
# 2. PREDICT WIND FIELD CENTRE
# ============================================================

def predict_wind_center(time_s):

    if time_s < 0:
        raise ValueError("Time cannot be negative")

    center_x = (
        CENTER_X
        + FIELD_VELOCITY_X * time_s
    )

    center_y = (
        CENTER_Y
        + FIELD_VELOCITY_Y * time_s
    )

    return center_x, center_y


# ============================================================
# 3. PREDICT LOCAL WIND CONDITIONS
# ============================================================

def get_predicted_wind(x, y, time_s):

    center_x, center_y = predict_wind_center(
        time_s
    )

    distance_squared = (
        (x - center_x)**2
        + (y - center_y)**2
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
        "wind_direction_deg": WIND_DIRECTION,
        "time_s": time_s,
        "center_x": center_x,
        "center_y": center_y
    }


# ============================================================
# 4. SAMPLE FUTURE WIND ALONG A ROUTE
# ============================================================

def sample_predicted_segment_wind(
    start,
    end,
    boat_speed,
    start_time_s=0.0,
    number_of_samples=20
):

    if boat_speed <= 0:
        raise ValueError("Boat speed must be positive")

    if number_of_samples < 1:
        raise ValueError("At least one sample required")

    if start_time_s < 0:
        raise ValueError("Start time cannot be negative")

    dx = end[0] - start[0]
    dy = end[1] - start[1]

    distance = math.hypot(dx, dy)

    if distance <= 0:
        raise ValueError("Zero-length segment")

    duration = distance / boat_speed

    sample_distance = distance / number_of_samples

    samples = []

    for i in range(number_of_samples):

        fraction = (
            (i + 0.5) / number_of_samples
        )

        x = start[0] + fraction * dx
        y = start[1] + fraction * dy

        arrival_time = (
            start_time_s
            + fraction * duration
        )

        wind = get_predicted_wind(
            x,
            y,
            arrival_time
        )

        samples.append({
            "x": x,
            "y": y,
            "distance": sample_distance,
            "time_s": arrival_time,
            "wind_speed_mps":
                wind["wind_speed_mps"],
            "wind_direction_deg":
                wind["wind_direction_deg"]
        })

    return samples


# ============================================================
# 5. INDEPENDENT MODEL TESTS
# ============================================================

if __name__ == "__main__":

    print("SAILWINT PREDICTIVE WIND FIELD")
    print("=" * 75)

    print("\nTEST 1: WIND FIELD MOVEMENT")
    print("-" * 75)

    for minute in [0, 15, 30, 60, 90, 120]:

        time_s = minute * 60

        cx, cy = predict_wind_center(time_s)

        print(
            f"Time: {minute:3d} min | "
            f"Centre: ({cx:7.1f}, {cy:7.1f}) m"
        )

    print("\nTEST 2: WIND AT FIXED LOCATIONS")
    print("-" * 75)

    locations = [
        ("Start", 0, 0),
        ("Original centre", 2000, 1500),
        ("Optimal waypoint", 1425, 2750),
        ("Goal", 4000, 3000)
    ]

    for name, x, y in locations:

        print(f"\n{name}")

        for minute in [0, 30, 60, 90, 120]:

            wind = get_predicted_wind(
                x,
                y,
                minute * 60
            )

            print(
                f"Time: {minute:3d} min | "
                f"Wind: "
                f"{wind['wind_speed_mps']:.3f} m/s"
            )

    print("\nTEST 3: VELOCITY-DEPENDENT PREDICTION")
    print("-" * 75)

    start = (0, 0)
    goal = (4000, 3000)

    for speed in [0.7, 1.0, 2.0]:

        print(f"\nBoat speed: {speed:.2f} m/s")

        samples = sample_predicted_segment_wind(
            start,
            goal,
            boat_speed=speed,
            start_time_s=0.0,
            number_of_samples=10
        )

        for i, sample in enumerate(
            samples,
            start=1
        ):

            print(
                f"Sample {i:2d} | "
                f"Arrival: "
                f"{sample['time_s']/60:6.2f} min | "
                f"Wind: "
                f"{sample['wind_speed_mps']:6.3f} m/s"
            )

        maximum_wind = max(
            s["wind_speed_mps"]
            for s in samples
        )

        print(
            f"Maximum encountered wind: "
            f"{maximum_wind:.3f} m/s"
        )

    print("\nTEST 4: NUMERICAL CONSISTENCY")
    print("-" * 75)

    # At t = 0, the predictive field must reproduce
    # the original static wind field.

    from wind_field import get_wind

    for _, x, y in locations:

        static = get_wind(x, y)

        predicted = get_predicted_wind(
            x, y, 0
        )

        assert math.isclose(
            static["wind_speed_mps"],
            predicted["wind_speed_mps"]
        )

    print("Initial field consistency: PASSED")

    # Check wind field displacement after one hour.

    cx, cy = predict_wind_center(3600)

    assert math.isclose(cx, 2720.0)
    assert math.isclose(cy, 1860.0)

    print("Wind field movement: PASSED")

    # Maximum wind must remain at the moving centre.

    for time_s in [0, 1800, 3600, 7200]:

        cx, cy = predict_wind_center(time_s)

        wind = get_predicted_wind(
            cx, cy, time_s
        )

        assert math.isclose(
            wind["wind_speed_mps"],
            BASE_WIND_SPEED + WIND_AMPLITUDE
        )

    print("Moving maximum wind: PASSED")

    # Verify segment sampling distance and timing.

    samples = sample_predicted_segment_wind(
        start,
        goal,
        boat_speed=1.0,
        number_of_samples=10
    )

    assert math.isclose(
        sum(s["distance"] for s in samples),
        5000.0
    )

    assert math.isclose(
        samples[0]["time_s"],
        250.0
    )

    assert math.isclose(
        samples[-1]["time_s"],
        4750.0
    )

    print("Spatial and temporal sampling: PASSED")

    # Verify that a delayed departure shifts
    # the prediction timestamps.

    delayed = sample_predicted_segment_wind(
        start,
        goal,
        boat_speed=1.0,
        start_time_s=600.0,
        number_of_samples=10
    )

    for original, shifted in zip(samples, delayed):

        assert math.isclose(
            shifted["time_s"] - original["time_s"],
            600.0
        )

    print("Delayed departure consistency: PASSED")

    print("\nALL PREDICTIVE WIND TESTS COMPLETED")
    