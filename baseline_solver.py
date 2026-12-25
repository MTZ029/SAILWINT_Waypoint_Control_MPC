"""SAILWINT simulation-only direct-route baseline solver."""

import math

from incremental_vessel_controller import (
    IncrementalVesselController
)

from mission_planner import (
    MissionConfig,
    MissionPlanner,
    SPEEDS
)

from predictive_wind_field import get_predicted_wind

from mission_data_logger import MissionDataLogger


CONVENTIONAL_SPEED = 2.0


# ============================================================
# 1. FIXED-SPEED DIRECT CONTROLLER
# ============================================================

class DirectRouteController(IncrementalVesselController):

    def __init__(
        self,
        config,
        reference_speed=CONVENTIONAL_SPEED,
        initial_heading=270.0,
        disturbed=False,
        wind=get_predicted_wind
    ):

        if (
            not math.isfinite(reference_speed)
            or not min(SPEEDS) <= reference_speed <= max(SPEEDS)
        ):
            raise ValueError("Invalid reference speed")

        if not math.isfinite(initial_heading):
            raise ValueError("Invalid initial heading")

        super().__init__(
            config=config,
            reserve=0.0,
            disturbed=disturbed, wind=wind
        )

        self.fixed_reference_speed = reference_speed
        self.heading = initial_heading % 360.0

    def replan(self):

        if self.status != "RUNNING":
            return

        # No optimization is performed.
        # Navigate directly to the next mandatory waypoint.

        self.segments = [
            {
                "start": self.position,
                "end": self.config.mandatory_waypoints[self.waypoint_index],
                "mandatory_arrival": True,
                "speed": self.fixed_reference_speed
            }
        ]

        # Disable periodic route recalculation.
        self.next_replan = math.inf


# ============================================================
# 2. GENERIC CONTROLLER SIMULATION
# ============================================================

def simulate_controller(
    controller,
    sample_interval=1.0
):

    logger = MissionDataLogger(
        sample_interval=sample_interval
    )

    state = controller.start_mission()

    logger.record(
        state,
        controller.planner.wind(
            *state["position"],
            state["time_s"]
        ),
        force=True
    )

    while state["status"] == "RUNNING":

        previous_time = state["time_s"]

        state = controller.step()

        if (
            state["status"] == "RUNNING"
            and state["time_s"] <= previous_time
        ):
            raise RuntimeError(
                "Simulation time did not advance"
            )

        wind = controller.planner.wind(
            *state["position"],
            state["time_s"]
        )

        logger.record(state, wind)

    logger.record(
        state,
        controller.planner.wind(
            *state["position"],
            state["time_s"]
        ),
        force=True
    )

    summary = logger.summary(
        auxiliary_power=controller.config.auxiliary_power
    )

    summary["deadline_s"] = controller.config.deadline

    summary["deadline_margin_s"] = (
        controller.config.deadline
        - summary["duration_s"]
    )

    summary["reason"] = state["reason"]

    return {
        "summary": summary,
        "logger": logger,
        "final_state": state
    }


# ============================================================
# 3. CONVENTIONAL BASELINE SOLVER
# ============================================================

def solve_conventional_baseline(
    config,
    reference_speed=CONVENTIONAL_SPEED,
    initial_heading=270.0,
    disturbed=False,
    sample_interval=1.0,
    wind=get_predicted_wind
):

    controller = DirectRouteController(
        config=config,
        reference_speed=reference_speed,
        initial_heading=initial_heading,
        disturbed=disturbed, wind=wind
    )

    result = simulate_controller(
        controller,
        sample_interval=sample_interval
    )

    result["summary"]["method"] = "CONVENTIONAL"
    result["summary"]["reference_speed_mps"] = reference_speed

    return result


# ============================================================
# SPEED-OPTIMIZED DIRECT BASELINE
# ============================================================

def optimize_direct_speed(
    config,
    reserve=300.0, wind=get_predicted_wind
):

    if (
        not math.isfinite(reserve)
        or not 0 <= reserve < config.deadline
    ):
        raise ValueError("Invalid planning reserve")

    planner = MissionPlanner(config, wind=wind)

    evaluated_candidates = 0

    def search(deadline):

        nonlocal evaluated_candidates

        feasible = []

        for speed in SPEEDS:

            evaluated_candidates += 1

            points = (config.start,) + config.mandatory_waypoints
            time = 0.0
            energy = 0.0
            legs = []
            for start, end in zip(points, points[1:]):
                if start == end:
                    continue
                leg = planner.evaluate_segment(
                    start, end, speed, time, deadline
                )
                if leg is None:
                    break
                legs.append(leg)
                time = leg["arrival_time"]
                energy += leg["energy_wh"]
                if energy > config.battery_capacity:
                    break
            else:
                if len(config.mandatory_waypoints) == 1 and legs:
                    feasible.append(legs[0])
                else:
                    feasible.append({
                        "speed": speed,
                        "energy_wh": energy,
                        "duration": time,
                        "segments": legs
                    })

        return feasible

    planning_deadline = (
        config.deadline - reserve
    )

    feasible = search(planning_deadline)

    reserve_released = False
    optimization_runs = 1

    if not feasible and reserve > 0:

        reserve_released = True
        optimization_runs += 1

        planning_deadline = config.deadline

        feasible = search(planning_deadline)

    best = min(
        feasible,
        key=lambda segment: segment["energy_wh"],
        default=None
    )

    return {
        "optimal_segment": best,
        "feasible_candidates": len(feasible),
        "evaluated_candidates": evaluated_candidates,
        "optimization_runs": optimization_runs,
        "reserve_released": reserve_released,
        "planning_deadline_s": planning_deadline
    }


class OptimizedDirectController(DirectRouteController):

    def __init__(
        self,
        config,
        initial_heading=270.0,
        disturbed=False,
        reserve=300.0, wind=get_predicted_wind
    ):

        super().__init__(
            config=config,
            initial_heading=initial_heading,
            disturbed=disturbed, wind=wind
        )

        if (
            not math.isfinite(reserve)
            or not 0 <= reserve < config.deadline
        ):
            raise ValueError("Invalid planning reserve")

        self.reserve = reserve
        self.optimization = None

    def replan(self):

        if self.status != "RUNNING":
            return

        # Select one cruising speed before departure; retain it at arrivals.
        if self.optimization is None:
            self.optimization = optimize_direct_speed(
                self.config, reserve=self.reserve, wind=self.planner.wind
            )
            self.reserve_released = self.optimization["reserve_released"]

        segment = self.optimization["optimal_segment"]
        if segment is None:
            self.fail("No feasible direct speed")
            return

        self.fixed_reference_speed = segment["speed"]
        super().replan()


def solve_optimized_direct_baseline(
    config,
    initial_heading=270.0,
    disturbed=False,
    reserve=300.0,
    sample_interval=1.0,
    wind=get_predicted_wind
):

    controller = OptimizedDirectController(
        config=config,
        initial_heading=initial_heading,
        disturbed=disturbed,
        reserve=reserve, wind=wind
    )

    result = simulate_controller(
        controller,
        sample_interval=sample_interval
    )

    summary = result["summary"]

    summary["method"] = "OPTIMIZED_DIRECT"

    optimization = controller.optimization

    segment = (
        optimization["optimal_segment"]
        if optimization is not None
        else None
    )

    summary["reference_speed_mps"] = (
        segment["speed"]
        if segment is not None
        else None
    )

    summary["predicted_energy_wh"] = (
        segment["energy_wh"]
        if segment is not None
        else None
    )

    summary["predicted_duration_s"] = (
        segment["duration"]
        if segment is not None
        else None
    )

    summary["optimization_runs"] = (
        optimization["optimization_runs"]
        if optimization is not None
        else 0
    )

    summary["evaluated_candidates"] = (
        optimization["evaluated_candidates"]
        if optimization is not None
        else 0
    )

    summary["feasible_candidates"] = (
        optimization["feasible_candidates"]
        if optimization is not None
        else 0
    )

    result["optimization"] = optimization

    return result




# ============================================================
# 4. DISPLAY MISSION RESULTS
# ============================================================

def print_summary(result):

    print("=" * 65)

    for key, value in result["summary"].items():

        if isinstance(value, float):
            print(f"{key:30s}: {value:.6f}")
        else:
            print(f"{key:30s}: {value}")

    print("=" * 65)


# ============================================================
# 5. INDEPENDENT VALIDATION TESTS
# ============================================================

def run_tests():

    print("SAILWINT CONVENTIONAL BASELINE SOLVER")

    # TEST 1: Short direct mission

    config = MissionConfig(
        goal=(0.0, 1000.0)
    )

    result = solve_conventional_baseline(config)

    summary = result["summary"]

    print("\nTEST 1: SHORT DIRECT MISSION")

    print_summary(result)

    assert summary["status"] == "SUCCESS"
    assert summary["goal_error_m"] <= 2.0
    assert summary["mpc_solves"] == 0
    assert summary["duration_s"] <= config.deadline

    assert math.isclose(
        summary["auxiliary_energy_wh"]
        + summary["propulsion_energy_wh"],
        summary["total_energy_wh"]
    )

    assert math.isclose(
        summary["final_soc_percent"],
        100.0 * (
            1.0
            - summary["total_energy_wh"]
            / config.battery_capacity
        )
    )

    print("Short direct mission: PASSED")

    result["logger"].save_csv(
        "data/analysis_tests/conventional_short.csv"
    )

    # TEST 2: Original five-kilometre mission

    config = MissionConfig(
        goal=(4000.0, 3000.0)
    )

    result = solve_conventional_baseline(config)

    summary = result["summary"]

    print("\nTEST 2: FIVE-KILOMETRE MISSION")

    print_summary(result)

    assert summary["status"] == "SUCCESS"
    assert summary["goal_error_m"] <= 2.0
    assert summary["mpc_solves"] == 0

    assert summary["distance_km"] >= (
        math.dist(config.start, config.goal) - 2.0
    ) / 1000.0

    assert all(
        0 <= row["thrust_n"] <= config.max_thrust
        for row in result["logger"].rows
    )

    print("Five-kilometre direct mission: PASSED")

    result["logger"].save_csv(
        "data/analysis_tests/conventional_5km.csv"
    )

    # TEST 3: Impossible deadline

    config = MissionConfig(
        goal=(0.0, 1000.0),
        deadline=10.0
    )

    result = solve_conventional_baseline(config)

    assert result["summary"]["status"] == "FAILED"
    assert result["summary"]["reason"] == "Deadline reached"

    print("Impossible deadline handling: PASSED")

    # TEST 4: Insufficient battery

    config = MissionConfig(
        goal=(0.0, 1000.0),
        battery_capacity=0.001
    )

    result = solve_conventional_baseline(config)

    assert result["summary"]["status"] == "FAILED"
    assert result["summary"]["reason"] == "Insufficient battery"

    print("Insufficient battery handling: PASSED")

    # TEST 5: Destination already reached

    config = MissionConfig(
        goal=(0.0, 0.0)
    )

    result = solve_conventional_baseline(config)

    assert result["summary"]["status"] == "SUCCESS"
    assert result["summary"]["duration_s"] == 0.0
    assert result["summary"]["total_energy_wh"] == 0.0

    print("Zero-distance mission handling: PASSED")

    # TEST 6: Invalid reference speed

    try:

        solve_conventional_baseline(
            MissionConfig(),
            reference_speed=-1.0
        )

    except ValueError:
        print("Invalid reference speed handling: PASSED")

    else:
        raise AssertionError(
            "Invalid speed was accepted"
        )

    print("\nALL CONVENTIONAL BASELINE TESTS PASSED")

    config = MissionConfig(
        goal=(300., 300.),
        mandatory_waypoints=((100., 0.), (100., 300.), (300., 300.))
    )
    for solver in (solve_conventional_baseline, solve_optimized_direct_baseline):
        result = solver(config)
        state = result["final_state"]
        assert state["status"] == "SUCCESS", state
        assert tuple(a["position"] for a in state["reached_waypoints"]) == config.mandatory_waypoints
        assert all(a["error_m"] <= 2.0 for a in state["reached_waypoints"])
        assert state["time_s"] <= config.deadline
        assert state["energy_wh"] <= config.battery_capacity
        assert state["solves"] == 0
        print_summary(result)
        print(solver.__name__, "MULTI-WAYPOINT: PASSED")
    print("ALL MULTI-WAYPOINT BASELINE TESTS PASSED")


if __name__ == "__main__":
    run_tests()
