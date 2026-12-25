from mission_planner import MissionConfig
from incremental_vessel_controller import (
    IncrementalVesselController
)

config = MissionConfig(
    goal=(300.0, 300.0),
    mandatory_waypoints=(
        (100.0, 0.0),
        (100.0, 300.0),
        (300.0, 300.0)
    )
)

controller = IncrementalVesselController(config)
state = controller.start_mission()

last_index = 0
last_time = 0.0
last_energy = 0.0

print("MULTI-WAYPOINT VESSEL SIMULATION")
print("=" * 60)

while state["status"] == "RUNNING":

    state = controller.step()

    assert state["time_s"] >= last_time
    assert state["energy_wh"] >= last_energy

    last_time = state["time_s"]
    last_energy = state["energy_wh"]

    if state["waypoint_index"] > last_index:

        for arrival in state["reached_waypoints"][last_index:]:

            print(
                f"WP {arrival['index'] + 1} REACHED | "
                f"Time: {arrival['time_s']:.1f} s | "
                f"Energy: {arrival['energy_wh']:.4f} Wh | "
                f"Error: {arrival['error_m']:.3f} m"
            )

        last_index = state["waypoint_index"]

print("\nFINAL STATE")

for key, value in state.items():
    print(f"{key}: {value}")

assert state["status"] == "SUCCESS"
assert state["waypoint_index"] == 3

assert tuple(
    item["position"]
    for item in state["reached_waypoints"]
) == config.mandatory_waypoints

assert all(
    item["error_m"] <= 2.0
    for item in state["reached_waypoints"]
)

assert state["time_s"] <= config.deadline
assert state["energy_wh"] <= config.battery_capacity
assert state["goal_error_m"] <= 2.0

print("\nMandatory waypoint sequence: PASSED")
print("Continuous mission clock: PASSED")
print("Continuous battery consumption: PASSED")
print("Arrival accuracy: PASSED")
print("Shared deadline: PASSED")

print("\nALL MULTI-WAYPOINT CONTROLLER TESTS PASSED")