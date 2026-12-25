"""SAILWINT simulation-only multi-waypoint planner."""

import math
from dataclasses import replace

from mission_planner import MissionConfig, MissionPlanner, SPEEDS
from predictive_wind_field import get_predicted_wind


class MultiWaypointPlanner:

    def __init__(self, config, wind=get_predicted_wind):

        self.config = config
        self.wind = wind

    def solve(
        self,
        position,
        current_time,
        remaining_energy,
        waypoint_index=0,
        deadline=None
    ):

        c = self.config
        deadline = c.deadline if deadline is None else deadline

        if not all(math.isfinite(v) for v in (
            *position, current_time, remaining_energy, deadline
        )):
            raise ValueError("Invalid mission state")

        if not 0 <= waypoint_index <= len(c.mandatory_waypoints):
            raise ValueError("Invalid waypoint index")

        if not 0 <= remaining_energy <= c.battery_capacity:
            raise ValueError("Invalid battery energy")

        if not 0 <= current_time <= deadline <= c.deadline:
            return None

        targets = c.mandatory_waypoints[waypoint_index:]

        if not targets:
            return {
                "segments": [],
                "energy_wh": 0.0,
                "arrival_time": current_time
            }

        points = (position,) + targets

        distances = [
            math.dist(a, b)
            for a, b in zip(points, points[1:])
        ]

        total_distance = sum(distances)
        available_time = deadline - current_time

        if total_distance / max(SPEEDS) > available_time:
            return None

        best = None

        # Test different mission-time allocations.
        for exponent in (0.75, 1.0, 1.25):

            weights = [d ** exponent for d in distances]
            total_weight = sum(weights)

            p = position
            t = current_time
            energy = remaining_energy
            segments = []
            feasible = True

            for i, target in enumerate(targets):

                distance = math.dist(p, target)

                if distance <= 0.01:
                    p = target
                    continue

                remaining_distance = sum(distances[i + 1:])

                latest_arrival = (
                    deadline
                    - remaining_distance / max(SPEEDS)
                )

                remaining_weight = sum(weights[i:])

                allocated_time = (
                    (deadline - t)
                    * weights[i]
                    / remaining_weight
                )

                leg_deadline = min(
                    latest_arrival,
                    t + max(
                        allocated_time,
                        distance / max(SPEEDS)
                    )
                )

                leg_config = replace(
                    c,
                    start=p,
                    goal=target,
                    mandatory_waypoints=(target,)
                )

                planner = MissionPlanner(
                    leg_config,
                    wind=self.wind
                )

                plan = planner.solve(
                    p,
                    t,
                    energy,
                    deadline=leg_deadline
                )

                if plan is None:
                    feasible = False
                    break

                for segment in plan["segments"]:

                    segment = dict(segment)

                    segment["mandatory_waypoint_index"] = (
                        waypoint_index + i
                    )

                    segment["mandatory_arrival"] = (
                        segment["end"] == target
                    )

                    segments.append(segment)

                energy -= plan["energy_wh"]
                t = plan["arrival_time"]
                p = target

            if not feasible:
                continue

            candidate = {
                "segments": segments,
                "energy_wh": remaining_energy - energy,
                "arrival_time": t
            }

            if (
                best is None
                or candidate["energy_wh"] < best["energy_wh"]
            ):
                best = candidate

        return best


def run_tests():

    print("SAILWINT MULTI-WAYPOINT PLANNER")
    print("=" * 60)

    config = MissionConfig(
        goal=(300.0, 300.0),
        mandatory_waypoints=(
            (100.0, 0.0),
            (100.0, 300.0),
            (300.0, 300.0)
        )
    )

    planner = MultiWaypointPlanner(config)

    plan = planner.solve(
        position=config.start,
        current_time=0.0,
        remaining_energy=config.battery_capacity
    )

    assert plan is not None

    reached = []

    for segment in plan["segments"]:

        print(
            f"{segment['start']} -> {segment['end']} | "
            f"{segment['speed']:.2f} m/s | "
            f"{segment['energy_wh']:.4f} Wh"
        )

        if segment["mandatory_arrival"]:
            reached.append(segment["end"])

    assert tuple(reached) == config.mandatory_waypoints

    print("\nMandatory waypoint sequence: PASSED")

    assert plan["arrival_time"] <= config.deadline

    print("Shared mission deadline: PASSED")

    assert plan["energy_wh"] <= config.battery_capacity

    print("Shared battery budget: PASSED")

    for a, b in zip(
        plan["segments"],
        plan["segments"][1:]
    ):

        assert a["end"] == b["start"]

        assert math.isclose(
            a["arrival_time"],
            b["departure_time"]
        )

    print("Continuous position and mission clock: PASSED")

    # Replan after reaching the first mandatory waypoint.

    replanned = planner.solve(
        position=(100.0, 0.0),
        current_time=600.0,
        remaining_energy=950.0,
        waypoint_index=1
    )

    assert replanned is not None

    remaining_targets = tuple(
        s["end"]
        for s in replanned["segments"]
        if s["mandatory_arrival"]
    )

    assert remaining_targets == config.mandatory_waypoints[1:]

    assert replanned["segments"][0]["departure_time"] == 600.0

    print("Remaining waypoint replanning: PASSED")

    assert planner.solve(
        config.start,
        0.0,
        1000.0,
        deadline=10.0
    ) is None

    print("Infeasible deadline rejection: PASSED")

    assert planner.solve(
        config.start,
        0.0,
        0.0
    ) is None

    print("Insufficient battery rejection: PASSED")

    print(f"\nTotal energy: {plan['energy_wh']:.4f} Wh")
    print(f"Duration: {plan['arrival_time']/60:.3f} min")

    print("\nALL MULTI-WAYPOINT PLANNER TESTS PASSED")


if __name__ == "__main__":
    run_tests()