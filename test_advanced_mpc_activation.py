
"""Genuine Method E activation tests.

Simulation only.
Deterministic worker delivery with genuine optimization.
"""

from copy import deepcopy
from time import perf_counter

from advanced_mpc_session import AdvancedMPCSession
from async_optimization_worker import WindSnapshot
from async_planning_pipeline import run_pipeline
from dataclasses import replace
from coupled_vessel_model_advanced import CoupledVessel
from steady_state_optimizer_advanced import optimize_trim
from future_state_predictor import ActiveNavigation, Leg
from safe_route_switching import signature


results = []


def check(name, condition):

    results.append(bool(condition))

    print(
        f"{'PASS' if condition else 'FAIL'} | {name}",
        flush=True
    )


class GenuineWorker:

    def __init__(self):

        self.job = None
        self.result = None
        self.submissions = 0

    def submit(self, job):

        if self.job is not None:
            raise RuntimeError("Worker busy")

        self.job = deepcopy(job)
        self.submissions += 1

    def calculate(self):

        assert self.job is not None

        start = perf_counter()

        self.result = run_pipeline(
            self.job
        )

        self.result["latency_seconds"] = (
            perf_counter() - start
        )

        return deepcopy(self.result)

    def poll(self):

        if self.result is None:
            return None

        result = self.result

        self.result = None
        self.job = None

        return result


def fixture(threshold):

    wind = WindSnapshot()

    w = wind(0, 0, 0)

    trim = optimize_trim(
        0.0,
        1.0,
        w["wind_speed_mps"],
        w["wind_direction_deg"],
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

    active = ActiveNavigation(vessel, legs)

    assert active.vessel.time == 0.0
    assert active.vessel.state.x == 0.0
    assert active.vessel.state.y == 0.0

    worker = GenuineWorker()

    session = AdvancedMPCSession(
        worker,
        interval=30.0,
        latency=5.0,
        threshold_wh=threshold,
        adaptive_latency=False,
        speeds=(1.0,),
        detour_fraction=0.0
    )

    session.start(
        active.vessel,
        active.legs,
        wind,
        deadline=300.0
    )

    return session, worker, wind


def physical(session):

    return deepcopy(
        signature(
            session.controller._active
        )
    )


def submit_and_calculate(session, worker):

    session.tick()

    assert worker.job is not None

    before = physical(session)

    result = worker.calculate()

    check(
        "Optimization cannot mutate actual vessel",
        physical(session) == before
    )

    print(
        "Pipeline status:",
        result["status"]
    )

    print(
        "Energy comparison:",
        result.get("energy_comparison")
    )

    return result


def advance_to(session, time_s):

    for _ in range(4000):

        current = session.get_state()["time_s"]

        if current >= time_s - 1e-9:
            return

        if session.status != "RUNNING":
            raise RuntimeError(
                session.get_state()["reason"]
            )

        session.tick(
            min(0.1, time_s - current)
        )

    raise RuntimeError(
        "Activation boundary not reached"
    )


def verify_ready(session, worker):

    result = submit_and_calculate(
        session,
        worker
    )

    assert result["status"] == "READY", result

    assert result["energy_comparison"][
        "accepted"
    ], result

    session.tick()

    assert session.get_state()[
        "candidate_pending"
    ]

    return result


def run_tests():

    print("\n=== A: DEFAULT ENERGY THRESHOLD ===\n")

    a, wa, wind = fixture(0.05)

    result = submit_and_calculate(a, wa)

    comparison = result["energy_comparison"]

    check(
        "Genuine candidate rejected",
        result["status"] == "REJECT"
    )

    check(
        "Insufficient energy improvement identified",
        comparison["reason"]
        == "INSUFFICIENT_ENERGY_IMPROVEMENT"
    )

    check(
        "Improvement below production threshold",
        0 < comparison["improvement_wh"] < 0.05
    )

    a.tick()

    check(
        "Rejected candidate not retained",
        not a.get_state()["candidate_pending"]
    )

    check(
        "Rejected candidate never activated",
        a.get_state()["route_activations"] == 0
    )

    a.close()

    print("\n=== B: GENUINE ROUTE ACTIVATION ===\n")

    b, wb, wind = fixture(0.0)

    result = verify_ready(b, wb)

    due = result["activation_time"]

    active = b.controller._active

    actual_vessel = active.vessel
    actual_battery = active.vessel.battery

    check(
        "Candidate accepted by energy policy",
        result["energy_comparison"]["accepted"]
    )

    check(
        "No premature activation",
        b.get_state()["route_activations"] == 0
    )

    advance_to(b, due)

    check(
        "Activation boundary reached precisely",
        abs(b.get_state()["time_s"] - due)
        < 1e-8
    )

    b.tick()

    check(
        "Genuine optimized route activated",
        b.get_state()["route_activations"] == 1
    )

    check(
        "Actual vessel object preserved",
        active.vessel is actual_vessel
    )

    check(
        "Actual battery history preserved",
        active.vessel.battery is actual_battery
    )

    check(
        "Guidance references actual vessel",
        active.guidance.vessel is actual_vessel
    )

    check(
        "Original mandatory waypoint count preserved",
        b.get_state()["waypoint_count"] == 2
    )

    # Prevent further optimization submissions.
    # This isolates the first accepted candidate.
    b.supervisor.next_plan = float("inf")

    for _ in range(3000):

        if b.status != "RUNNING":
            break

        b.tick()

    final = b.get_state()

    check(
        "Optimized mission succeeds",
        final["status"] == "SUCCESS"
    )

    check(
        "Original mandatory waypoints reached",
        final["reached_waypoints"]
        == final["mandatory_waypoints"]
    )

    predicted_energy = result[
        "candidate_evaluation"
    ]["final_energy_wh"]

    actual_energy = final["energy_wh"]

    check(
        "Predicted and actual final energy agree",
        abs(predicted_energy - actual_energy)
        < 1e-7
    )

    check(
        "Battery energy accounting balanced",
        abs(
            final["battery"][
                "energy_balance_error_wh"
            ]
        ) < 1e-7
    )

    print("\nActivated mission summary:")

    print(
        "Mission time [s]:",
        final["time_s"]
    )

    print(
        "Predicted final energy [Wh]:",
        predicted_energy
    )

    print(
        "Actual final energy [Wh]:",
        actual_energy
    )

    print(
        "Prediction error [Wh]:",
        abs(predicted_energy - actual_energy)
    )

    print(
        "Battery gain [Wh]:",
        final["battery_gain_wh"]
    )

    print(
        "Final SOC [%]:",
        final["soc_percent"]
    )

    b.close()

    print("\n=== C: PAUSE BEFORE ACTIVATION ===\n")

    c, wc, wind = fixture(0.0)

    result = verify_ready(c, wc)

    before = physical(c)

    check(
        "Accepted candidate awaiting activation",
        c.get_state()["candidate_pending"]
    )

    check(
        "Pause accepted",
        c.pause()
    )

    check(
        "Prepared candidate immediately discarded",
        not c.get_state()["candidate_pending"]
    )

    for _ in range(20):
        c.tick()

    check(
        "Paused physical state unchanged",
        physical(c) == before
    )

    check(
        "Resume accepted",
        c.resume()
    )

    c.tick()

    advance_to(
        c,
        result["activation_time"] + 0.1
    )

    check(
        "Pre-pause candidate never activated",
        c.get_state()["route_activations"] == 0
    )

    c.close()

    print("\n=== D: FORECAST REVISION CHANGE ===\n")

    d, wd, wind = fixture(0.0)

    result = verify_ready(d, wd)

    old_revision = d.get_state()[
        "forecast_revision"
    ]

    d.update_wind(
        WindSnapshot(
            speed=wind.speed,
            direction=90.0
        )
    )

    d.tick()

    check(
        "Forecast revision incremented",
        d.get_state()["forecast_revision"]
        == old_revision + 1
    )

    check(
        "Stale prepared candidate discarded",
        not d.get_state()["candidate_pending"]
    )

    advance_to(
        d,
        result["activation_time"] + 0.1
    )

    check(
        "Stale forecast candidate never activated",
        d.get_state()["route_activations"] == 0
    )

    d.close()

    print("\n=== E: ABORT BEFORE ACTIVATION ===\n")

    e, we, wind = fixture(0.0)

    result = verify_ready(e, we)

    check(
        "Abort accepted",
        e.abort()
    )

    before = physical(e)

    for _ in range(100):
        e.tick()

    check(
        "Prepared candidate discarded after abort",
        not e.get_state()["candidate_pending"]
    )

    check(
        "Aborted physical state unchanged",
        physical(e) == before
    )

    check(
        "No activation after abort",
        e.get_state()["route_activations"] == 0
    )

    check(
        "No new optimization after abort",
        we.submissions == 1
    )

    e.close()

    print("\n" + "=" * 60)

    print(
        f"CHECKS PASSED: "
        f"{sum(results)} / {len(results)}"
    )

    print("=" * 60)

    if not all(results):
        raise SystemExit(1)


if __name__ == "__main__":
    run_tests()
