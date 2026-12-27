
"""Independent advanced mission lifecycle validation."""

import math
from copy import deepcopy
from dataclasses import replace

from advanced_mission_controller import AdvancedMissionController
from async_optimization_worker import WindSnapshot
from coupled_vessel_model_advanced import CoupledVessel
from steady_state_optimizer_advanced import optimize_trim
from future_state_predictor import Leg
from safe_route_switching import signature


results = []


def check(name, condition):

    results.append(bool(condition))

    print(
        f"{'PASS' if condition else 'FAIL'} | {name}",
        flush=True
    )


def fixture(deadline=300.0):

    wind = WindSnapshot(
        speed=7.0,
        direction=270.0
    )

    trim = optimize_trim(
        0.0,
        1.0,
        7.0,
        270.0,
        initial_soc=80.0
    )

    assert trim is not None

    vessel = CoupledVessel(
        replace(trim["state"], x=0.0, y=0.0),
        initial_soc=80.0
    )

    legs = (
        Leg((0.0, 0.0), (0.0, 15.0), 1.0, True),
        Leg((0.0, 15.0), (10.0, 60.0), 1.0, True)
    )

    controller = AdvancedMissionController()

    controller.start(
        vessel,
        legs,
        wind,
        deadline
    )

    return controller, vessel, legs, wind


def physical_signature(controller):

    return deepcopy(
        signature(controller._active)
    )


def run_tests():

    print("\n=== ADVANCED MISSION LIFECYCLE ===\n")

    idle = AdvancedMissionController()

    check(
        "Initial IDLE state",
        idle.get_state()["status"] == "IDLE"
    )

    check(
        "Idle tick does not start navigation",
        idle.tick()["status"] == "IDLE"
    )

    c, vessel, legs, wind = fixture()

    check("Mission starts", c.status == "RUNNING")

    check(
        "Two mandatory waypoints",
        c.get_state()["waypoint_count"] == 2
    )

    check(
        "Initial vessel is independently owned",
        c._active.vessel is not vessel
    )

    for _ in range(20):
        c.tick()

    state = c.get_state()

    check(
        "Simulation time advances",
        abs(state["time_s"] - 2.0) < 1e-8
    )

    check(
        "Vessel position advances",
        math.hypot(
            state["vessel"]["x"],
            state["vessel"]["y"]
        ) > 0
    )

    check(
        "Original vessel remains unchanged",
        vessel.time == 0.0
    )

    original_version = c.mission_version
    before = physical_signature(c)
    battery_before = deepcopy(state["battery"])

    check("Pause accepted", c.pause())

    for _ in range(50):
        c.tick()

    check(
        "Paused physical state and guidance frozen",
        physical_signature(c) == before
    )

    check(
        "Paused battery accounting frozen",
        c.get_state()["battery"] == battery_before
    )

    check(
        "Pre-pause mission identity invalid",
        not c.identity_is_current(original_version)
    )

    check(
        "Repeated pause rejected",
        not c.pause()
    )

    check("Resume accepted", c.resume())

    check(
        "Resume preserves controller memory",
        physical_signature(c) == before
    )

    check(
        "Old identity remains invalid after resume",
        not c.identity_is_current(original_version)
    )

    check(
        "Current mission identity valid",
        c.identity_is_current(c.mission_version)
    )

    c.tick()

    check(
        "Navigation continues after resume",
        abs(c.get_state()["time_s"] - 2.1) < 1e-8
    )

    print("\n=== TELEMETRY AND FORECAST ===\n")

    snapshot = c.get_state()
    original = deepcopy(snapshot)

    snapshot["vessel"]["x"] = 99999
    snapshot["battery"].clear()

    check(
        "Telemetry mutation cannot alter vessel",
        c.get_state() == original
    )

    check(
        "Initial forecast revision",
        original["forecast_revision"] == 0
    )

    c.update_wind(wind)

    check(
        "Unchanged wind retains revision",
        c.get_state()["forecast_revision"] == 0
    )

    c.update_wind(
        WindSnapshot(speed=7.0, direction=280.0)
    )

    check(
        "Changed wind increments revision",
        c.get_state()["forecast_revision"] == 1
    )

    c.update_wind(wind)

    check(
        "Restored wind increments revision again",
        c.get_state()["forecast_revision"] == 2
    )

    print("\n=== COMPLETE MULTI-WAYPOINT MISSION ===\n")

    for _ in range(3000):

        if c.status != "RUNNING":
            break

        c.tick()

    final = c.get_state()

    check(
        "Mission completes successfully",
        final["status"] == "SUCCESS"
    )

    check(
        "Mandatory waypoints reached in order",
        final["reached_waypoints"] == (
            (0.0, 15.0),
            (10.0, 60.0)
        )
    )

    error = math.dist(
        (
            final["vessel"]["x"],
            final["vessel"]["y"]
        ),
        (10.0, 60.0)
    )

    check("Final arrival within 2 m", error <= 2.0)

    check(
        "Battery energy balance",
        abs(
            final["battery"]["energy_balance_error_wh"]
        ) < 1e-7
    )

    check(
        "Mission deadline respected",
        final["time_s"] <= 300.0 + 1e-9
    )

    for _ in range(10):
        c.tick()

    check(
        "Completed mission cannot advance",
        c.get_state() == final
    )

    print("\nMission summary:")
    print("Status:", final["status"])
    print("Reason:", final["reason"])
    print("Time [s]:", final["time_s"])
    print("Arrival error [m]:", error)
    print("Battery gain [Wh]:", final["battery_gain_wh"])
    print("Final SOC [%]:", final["soc_percent"])

    print("\n=== ABORT AND DEADLINE PROTECTION ===\n")

    a, _, _, _ = fixture()

    a.tick()
    version = a.mission_version

    check("Running mission abort accepted", a.abort())

    aborted = a.get_state()

    for _ in range(10):
        a.tick()

    check(
        "Aborted mission remains frozen",
        a.get_state() == aborted
    )

    check(
        "Aborted identity invalidated",
        not a.identity_is_current(version)
    )

    check(
        "Aborted mission cannot resume",
        not a.resume()
    )

    p, _, _, _ = fixture()

    p.tick()
    p.pause()

    check(
        "Paused mission can be aborted",
        p.abort() and p.status == "ABORTED"
    )

    d, _, _, _ = fixture(deadline=0.35)

    for _ in range(10):
        d.tick()

    check(
        "Deadline produces FAILED state",
        d.status == "FAILED"
    )

    check(
        "Final timestep clipped to deadline",
        abs(d.get_state()["time_s"] - 0.35) < 1e-8
    )

    check(
        "Deadline failure reason recorded",
        d.reason == "Mission deadline reached"
    )

    print("\n=== INPUT VALIDATION AND RESTART ===\n")

    r, v, route, w = fixture()

    try:
        r.start(v, route, w, 300.0)
        rejected = False
    except RuntimeError:
        rejected = True

    check("Active mission replacement rejected", rejected)

    r.abort()
    old_version = r.mission_version

    r.start(v, route, w, 300.0)

    check(
        "New mission after abort",
        r.status == "RUNNING"
        and r.get_state()["time_s"] == 0.0
    )

    check(
        "New mission has distinct identity",
        r.mission_version > old_version
    )

    invalid = AdvancedMissionController()

    try:
        invalid.start(v, (), w, 300.0)
        rejected = False
    except ValueError:
        rejected = True

    check("Empty route rejected", rejected)

    try:
        invalid.start(v, route, w, 0.0)
        rejected = False
    except ValueError:
        rejected = True

    check("Invalid deadline rejected", rejected)

    try:
        invalid.start(
            v,
            (
                Leg(
                    (0.0, 0.0),
                    (0.0, 15.0),
                    -1.0,
                    True
                ),
            ),
            w,
            300.0
        )
        rejected = False
    except ValueError:
        rejected = True

    check("Negative reference speed rejected", rejected)

    r.close()

    check(
        "Controller closes",
        r.status == "CLOSED"
    )

    closed = r.get_state()

    check(
        "Closed controller cannot advance",
        r.tick() == closed
    )

    try:
        r.start(v, route, w, 300.0)
        rejected = False
    except RuntimeError:
        rejected = True

    check("Closed controller cannot restart", rejected)

    print("\n" + "=" * 60)
    print(f"CHECKS PASSED: {sum(results)} / {len(results)}")
    print("=" * 60)

    if not all(results):
        raise SystemExit(1)


if __name__ == "__main__":
    run_tests()
