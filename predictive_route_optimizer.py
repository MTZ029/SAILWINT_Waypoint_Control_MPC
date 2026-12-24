
"""SAILWINT time-dependent energy-aware route optimizer."""

import math
import time

from predictive_wind_field import (
    sample_predicted_segment_wind
)

from wind_model import (
    calculate_apparent_wind,
    calculate_aerodynamic_force
)

from hydrodynamic_model import (
    calculate_propulsion_requirement
)


# ============================================================
# 1. MISSION PARAMETERS
# ============================================================

START = (0.0, 0.0)
GOAL = (4000.0, 3000.0)

MAX_DURATION = 7200.0
BATTERY_CAPACITY = 1000.0
MAX_THRUST = 250.0

COMBINED_EFFICIENCY = 0.524875
AUXILIARY_POWER = 15.0

WAYPOINT_STEP = 500
NUMBER_OF_SAMPLES = 20

SPEEDS = [
    round(i / 10, 2)
    for i in range(3, 31)
]

STATIC_WAYPOINT = (1425.0, 2750.0)
STATIC_SPEEDS = [0.79, 0.79]


# ============================================================
# 2. SEGMENT GEOMETRY
# ============================================================

def calculate_geometry(start, end):

    dx = end[0] - start[0]
    dy = end[1] - start[1]

    distance = math.hypot(dx, dy)

    heading = math.degrees(
        math.atan2(dx, dy)
    ) % 360

    return distance, heading


# ============================================================
# 3. PREDICT SEGMENT ENERGY
# ============================================================

def evaluate_segment(
    start,
    end,
    speed,
    start_time_s
):

    distance, heading = calculate_geometry(
        start, end
    )

    if distance <= 0 or speed <= 0:
        return None

    duration = distance / speed

    if start_time_s + duration > MAX_DURATION:
        return None

    samples = sample_predicted_segment_wind(
        start,
        end,
        boat_speed=speed,
        start_time_s=start_time_s,
        number_of_samples=NUMBER_OF_SAMPLES
    )

    energy_wh = 0.0
    maximum_wind = 0.0
    maximum_thrust = 0.0

    for sample in samples:

        apparent = calculate_apparent_wind(
            sample["wind_speed_mps"],
            sample["wind_direction_deg"],
            speed,
            heading
        )

        aerodynamic = calculate_aerodynamic_force(
            apparent["apparent_speed"],
            apparent["relative_angle"]
        )

        propulsion = calculate_propulsion_requirement(
            speed,
            aerodynamic["surge_force"]
        )

        thrust = propulsion["required_thrust"]

        # Reject speeds requiring active braking
        # or exceeding available propulsion thrust.

        if thrust < 0 or thrust > MAX_THRUST:
            return None

        mechanical_power = thrust * speed

        electrical_power = (
            mechanical_power / COMBINED_EFFICIENCY
            + AUXILIARY_POWER
        )

        sample_duration = (
            sample["distance"] / speed
        )

        energy_wh += (
            electrical_power
            * sample_duration / 3600
        )

        maximum_wind = max(
            maximum_wind,
            sample["wind_speed_mps"]
        )

        maximum_thrust = max(
            maximum_thrust,
            thrust
        )

    return {
        "start": start,
        "end": end,
        "speed": speed,
        "distance": distance,
        "heading": heading,
        "duration": duration,
        "departure_time": start_time_s,
        "arrival_time": start_time_s + duration,
        "energy_wh": energy_wh,
        "maximum_wind": maximum_wind,
        "maximum_thrust": maximum_thrust
    }


# ============================================================
# 4. ASSEMBLE COMPLETE ROUTE
# ============================================================

def assemble_route(waypoints, segments):

    if any(segment is None for segment in segments):
        return None

    energy = sum(
        s["energy_wh"] for s in segments
    )

    duration = sum(
        s["duration"] for s in segments
    )

    distance = sum(
        s["distance"] for s in segments
    )

    if duration > MAX_DURATION:
        return None

    if energy > BATTERY_CAPACITY:
        return None

    return {
        "waypoints": waypoints,
        "segments": segments,
        "energy_wh": energy,
        "duration": duration,
        "distance": distance,
        "soc": (
            100 * (1 - energy / BATTERY_CAPACITY)
        )
    }


# ============================================================
# 5. EVALUATE A FIXED ROUTE AND SPEED PROFILE
# ============================================================

def evaluate_fixed_route(waypoints, speeds):

    if len(speeds) != len(waypoints) - 1:
        raise ValueError("Invalid speed profile")

    segments = []
    current_time = 0.0

    for i, speed in enumerate(speeds):

        segment = evaluate_segment(
            waypoints[i],
            waypoints[i + 1],
            speed,
            current_time
        )

        if segment is None:
            return None

        segments.append(segment)

        current_time = segment["arrival_time"]

    return assemble_route(
        waypoints,
        segments
    )


# ============================================================
# 6. OPTIMIZE DIRECT ROUTE
# ============================================================

def optimize_direct_route():

    best = None

    for speed in SPEEDS:

        solution = evaluate_fixed_route(
            [START, GOAL],
            [speed]
        )

        if solution is None:
            continue

        if (
            best is None
            or solution["energy_wh"] < best["energy_wh"]
        ):

            best = solution

    return best


# ============================================================
# 7. OPTIMIZE A TWO-SEGMENT ROUTE
# ============================================================

def optimize_waypoint(waypoint):

    best = None

    distance_1, _ = calculate_geometry(
        START, waypoint
    )

    distance_2, _ = calculate_geometry(
        waypoint, GOAL
    )

    if distance_1 <= 0 or distance_2 <= 0:
        return None

    for speed_1 in SPEEDS:

        duration_1 = distance_1 / speed_1

        # Reject first-segment speeds that make
        # the remaining mission impossible.

        minimum_duration_2 = (
            distance_2 / max(SPEEDS)
        )

        if (
            duration_1 + minimum_duration_2
            > MAX_DURATION
        ):
            continue

        segment_1 = evaluate_segment(
            START,
            waypoint,
            speed_1,
            start_time_s=0.0
        )

        if segment_1 is None:
            continue

        # This is the temporal coupling.
        # Segment 2 starts when segment 1 finishes.

        departure_2 = segment_1["arrival_time"]

        for speed_2 in SPEEDS:

            duration_2 = distance_2 / speed_2

            if (
                departure_2 + duration_2
                > MAX_DURATION
            ):
                continue

            segment_2 = evaluate_segment(
                waypoint,
                GOAL,
                speed_2,
                start_time_s=departure_2
            )

            if segment_2 is None:
                continue

            solution = assemble_route(
                [START, waypoint, GOAL],
                [segment_1, segment_2]
            )

            if solution is None:
                continue

            if (
                best is None
                or solution["energy_wh"]
                < best["energy_wh"]
            ):

                best = solution

    return best


# ============================================================
# 8. GENERATE CANDIDATE WAYPOINTS
# ============================================================

def generate_waypoints():

    waypoints = []

    for x in range(0, 4001, WAYPOINT_STEP):

        for y in range(0, 3001, WAYPOINT_STEP):

            waypoint = (float(x), float(y))

            if waypoint in (START, GOAL):
                continue

            waypoints.append(waypoint)

    return waypoints


# ============================================================
# 9. GLOBAL DISCRETE SEARCH
# ============================================================

def search_predictive_route(direct, static):

    best = direct

    # Retain the previous static solution as
    # a candidate if it is still feasible.

    if static is not None:

        if (
            best is None
            or static["energy_wh"] < best["energy_wh"]
        ):
            best = static

    waypoints = generate_waypoints()

    feasible_routes = 0

    print("\nSEARCHING PREDICTIVE ROUTES")
    print("-" * 75)

    for i, waypoint in enumerate(
        waypoints, start=1
    ):

        solution = optimize_waypoint(waypoint)

        if solution is not None:

            feasible_routes += 1

            if (
                best is None
                or solution["energy_wh"]
                < best["energy_wh"]
            ):

                best = solution

                print(
                    f"New best | "
                    f"Waypoint: {waypoint} | "
                    f"Energy: "
                    f"{best['energy_wh']:.4f} Wh"
                )

        if i % 10 == 0:

            print(
                f"Progress: {i}/{len(waypoints)}"
            )

    print(
        f"Feasible waypoint routes: "
        f"{feasible_routes}/{len(waypoints)}"
    )

    return best


# ============================================================
# 10. DISPLAY RESULTS
# ============================================================

def print_route(name, solution):

    print(f"\n{name}")
    print("=" * 75)

    if solution is None:

        print("No feasible solution")
        return

    print(f"Waypoints: {solution['waypoints']}")

    for i, segment in enumerate(
        solution["segments"], start=1
    ):

        print(f"\nSegment {i}")
        print("-" * 60)

        print(
            f"Distance: "
            f"{segment['distance']:.2f} m"
        )

        print(
            f"Heading: "
            f"{segment['heading']:.2f} deg"
        )

        print(
            f"Velocity: "
            f"{segment['speed']:.3f} m/s"
        )

        print(
            f"Departure: "
            f"{segment['departure_time']/60:.2f} min"
        )

        print(
            f"Arrival: "
            f"{segment['arrival_time']/60:.2f} min"
        )

        print(
            f"Maximum sampled wind: "
            f"{segment['maximum_wind']:.3f} m/s"
        )

        print(
            f"Maximum sampled thrust: "
            f"{segment['maximum_thrust']:.2f} N"
        )

        print(
            f"Energy: "
            f"{segment['energy_wh']:.4f} Wh"
        )

    print("\nTOTAL MISSION PERFORMANCE")
    print("-" * 60)

    print(
        f"Distance: "
        f"{solution['distance']/1000:.4f} km"
    )

    print(
        f"Duration: "
        f"{solution['duration']/60:.4f} min"
    )

    print(
        f"Total energy: "
        f"{solution['energy_wh']:.4f} Wh"
    )

    print(
        f"Final SOC: "
        f"{solution['soc']:.4f}%"
    )


# ============================================================
# 11. MAIN EXPERIMENT
# ============================================================

if __name__ == "__main__":

    print("SAILWINT PREDICTIVE ROUTE OPTIMIZATION")
    print("=" * 75)

    print(f"Start: {START}")
    print(f"Goal: {GOAL}")
    print(f"Deadline: {MAX_DURATION/60:.1f} min")
    print(f"Waypoint resolution: {WAYPOINT_STEP} m")
    print("Speed resolution: 0.10 m/s")
    print(f"Wind samples: {NUMBER_OF_SAMPLES}")

    start_clock = time.perf_counter()

    direct = optimize_direct_route()

    static = evaluate_fixed_route(
        [START, STATIC_WAYPOINT, GOAL],
        STATIC_SPEEDS
    )

    predictive = search_predictive_route(
        direct,
        static
    )

    elapsed = time.perf_counter() - start_clock

    print_route(
        "STRATEGY A: PREDICTIVE DIRECT ROUTE",
        direct
    )

    print_route(
        "STRATEGY B: PREVIOUS STATIC PLAN",
        static
    )

    print_route(
        "STRATEGY C: PREDICTIVE OPTIMAL ROUTE",
        predictive
    )

    if predictive is None:
        raise RuntimeError("No feasible mission")

    print("\nOPTIMIZATION PERFORMANCE")
    print("=" * 75)

    for name, baseline in [
        ("Direct route", direct),
        ("Previous static plan", static)
    ]:

        if baseline is None:

            print(f"{name}: Infeasible")
            continue

        saved = (
            baseline["energy_wh"]
            - predictive["energy_wh"]
        )

        percentage = (
            100 * saved / baseline["energy_wh"]
        )

        print(
            f"Saving vs {name}: "
            f"{saved:.4f} Wh "
            f"({percentage:.2f}%)"
        )

    print(
        f"Total computation time: "
        f"{elapsed:.3f} s"
    )

    # ========================================================
    # 12. VALIDATION
    # ========================================================

    print("\nMISSION VALIDATION")
    print("=" * 75)

    assert predictive["duration"] <= MAX_DURATION

    print("Mission deadline: PASSED")

    assert predictive["energy_wh"] <= BATTERY_CAPACITY

    print("Battery constraint: PASSED")

    for segment in predictive["segments"]:

        assert segment["maximum_thrust"] <= MAX_THRUST

    print("Sampled thrust constraint: PASSED")

    segments = predictive["segments"]

    for first, second in zip(
        segments, segments[1:]
    ):

        assert math.isclose(
            first["arrival_time"],
            second["departure_time"]
        )

    print("Temporal coupling consistency: PASSED")

    assert predictive["waypoints"][0] == START
    assert predictive["waypoints"][-1] == GOAL

    print("Mission endpoints: PASSED")

    for baseline in [direct, static]:

        if baseline is not None:

            assert (
                predictive["energy_wh"]
                <= baseline["energy_wh"] + 1e-9
            )

    print("Baseline comparison: PASSED")

    print("\nALL PREDICTIVE OPTIMIZATIONS COMPLETED")
