
"""SAILWINT simulation-only terminal approach controller.

Reduces the planned speed near the final destination
to improve manoeuvrability and waypoint capture.
"""

import math


# Initial tuning parameters.
APPROACH_GAIN = 0.05       # 1/s
MIN_APPROACH_SPEED = 0.1  # m/s


def calculate_approach_speed(
    planned_speed,
    remaining_distance,
    approach_gain=APPROACH_GAIN,
    min_speed=MIN_APPROACH_SPEED
):

    """Calculate the distance-dependent speed reference."""

    if not all(
        math.isfinite(value)
        for value in (
            planned_speed,
            remaining_distance,
            approach_gain,
            min_speed
        )
    ):
        raise ValueError("Non-finite approach parameter")

    if planned_speed < 0:
        raise ValueError("Invalid planned speed")

    if remaining_distance < 0:
        raise ValueError("Invalid remaining distance")

    if approach_gain <= 0:
        raise ValueError("Invalid approach gain")

    if min_speed <= 0:
        raise ValueError("Invalid minimum speed")

    approach_speed = max(
        min_speed,
        approach_gain * remaining_distance
    )

    reference_speed = min(
        planned_speed,
        approach_speed
    )

    return reference_speed


# ============================================================
# INDEPENDENT VALIDATION
# ============================================================

def run_tests():

    print("SAILWINT TERMINAL APPROACH CONTROLLER")
    print("=" * 60)

    cases = [
        (2.0, 100.0, 2.0),
        (2.0, 40.0, 2.0),
        (2.0, 20.0, 1.0),
        (2.0, 10.0, 0.5),
        (2.0, 5.0, 0.25),
        (2.0, 2.0, 0.1),
        (2.0, 1.0, 0.1),
        (0.5, 100.0, 0.5),
        (0.5, 5.0, 0.25),
        (0.05, 5.0, 0.05),
        (0.0, 100.0, 0.0)
    ]

    print(
        f"{'Planned':>10}"
        f"{'Distance':>12}"
        f"{'Reference':>12}"
        f"{'Result':>12}"
    )

    for planned, distance, expected in cases:

        result = calculate_approach_speed(
            planned,
            distance
        )

        assert math.isclose(
            result,
            expected,
            abs_tol=1e-10
        )

        print(
            f"{planned:10.3f}"
            f"{distance:12.3f}"
            f"{result:12.3f}"
            f"{'PASSED':>12}"
        )

    print("\nSpeed profile validation: PASSED")

    # The approach controller must never increase
    # the speed selected by the planner.

    for planned in (0.3, 0.5, 1.0, 2.0, 3.0):

        for distance in range(101):

            result = calculate_approach_speed(
                planned,
                distance
            )

            assert 0 <= result <= planned

    print("Planned speed constraint: PASSED")

    # Speed must decrease or remain constant
    # as the vessel approaches the destination.

    for planned in (0.3, 0.5, 1.0, 2.0, 3.0):

        speeds = [
            calculate_approach_speed(planned, d)
            for d in range(101)
        ]

        assert all(
            b >= a
            for a, b in zip(speeds, speeds[1:])
        )

    print("Monotonic speed profile: PASSED")

    invalid_cases = [
        (-1.0, 10.0),
        (2.0, -10.0),
        (float("nan"), 10.0),
        (2.0, float("inf"))
    ]

    for planned, distance in invalid_cases:

        try:

            calculate_approach_speed(
                planned,
                distance
            )

        except ValueError:

            pass

        else:

            raise AssertionError(
                "Invalid parameter accepted"
            )

    print("Invalid input rejection: PASSED")

    print("\nALL TERMINAL APPROACH TESTS PASSED")


if __name__ == "__main__":

    run_tests()
