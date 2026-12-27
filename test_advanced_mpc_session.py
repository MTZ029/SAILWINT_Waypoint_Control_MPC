
"""Controlled-worker tests for the incremental MPC session."""

from copy import deepcopy
from dataclasses import replace

from advanced_mpc_session import AdvancedMPCSession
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


class ControlledWorker:

    def __init__(self):

        self.job = None
        self.result = None
        self.submissions = []

    def submit(self, job):

        if self.job is not None:
            raise RuntimeError("Worker busy")

        self.job = deepcopy(job)

        self.submissions.append(
            deepcopy(job)
        )

    def poll(self):

        if self.result is None:
            return None

        result = self.result

        self.result = None
        self.job = None

        return result

    def reject_pending(self):

        assert self.job is not None

        job = self.job

        self.result = dict(
            request_id=job.request_id,
            mission_version=job.mission_version,
            forecast_revision=job.forecast_revision,
            status="REJECT",
            reason="Controlled test rejection",
            latency_seconds=0.5
        )


def fixture():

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
        replace(
            trim["state"],
            x=0.0,
            y=0.0
        ),
        initial_soc=80.0
    )

    legs = (
        Leg((0.0, 0.0), (0.0, 15.0), 1.0, True),
        Leg((0.0, 15.0), (10.0, 60.0), 1.0, True)
    )

    worker = ControlledWorker()

    session = AdvancedMPCSession(
        worker,
        interval=30.0,
        latency=15.0,
        threshold_wh=0.05
    )

    session.start(
        vessel,
        legs,
        wind,
        deadline=300.0
    )

    return session, worker


def physical(session):

    return deepcopy(
        signature(
            session.controller._active
        )
    )


def run_tests():

    print("\n=== INCREMENTAL METHOD E SESSION ===\n")

    s, w = fixture()

    check(
        "Session starts",
        s.status == "RUNNING"
    )

    check(
        "Method E threshold preserved",
        s.get_state()["energy_threshold_wh"] == 0.05
    )

    check(
        "Original waypoint count preserved",
        s.get_state()["waypoint_count"] == 2
    )

    s.tick()

    check(
        "Optimization request submitted",
        len(w.submissions) == 1
    )

    check(
        "Optimization pending",
        s.get_state()["optimization_pending"]
    )

    check(
        "Navigation advances during planning",
        s.get_state()["time_s"] > 0
    )

    for _ in range(19):
        s.tick()

    check(
        "Navigation reaches two seconds",
        abs(s.get_state()["time_s"] - 2.0) < 1e-8
    )

    check(
        "No overlapping optimization submissions",
        len(w.submissions) == 1
    )

    print("\n=== PAUSE AND STALE RESULT ===\n")

    before = physical(s)

    old_version = (
        s.controller.mission_version
    )

    check("Pause accepted", s.pause())

    for _ in range(20):
        s.tick()

    check(
        "Paused vessel and controller frozen",
        physical(s) == before
    )

    check(
        "No new optimization while paused",
        len(w.submissions) == 1
    )

    check(
        "Mission version invalidated",
        s.controller.mission_version != old_version
    )

    w.reject_pending()

    s.tick()

    check(
        "Outstanding result drained while paused",
        not s.get_state()["optimization_pending"]
    )

    check(
        "No candidate waiting during pause",
        not s.get_state()["candidate_pending"]
    )

    check(
        "No activation during pause",
        s.get_state()["route_activations"] == 0
    )

    check(
        "Pause state still unchanged",
        physical(s) == before
    )

    print("\n=== RESUME ===\n")

    check("Resume accepted", s.resume())

    check(
        "Controller memory preserved on resume",
        physical(s) == before
    )

    s.tick()

    check(
        "Navigation resumes",
        abs(s.get_state()["time_s"] - 2.1) < 1e-8
    )

    check(
        "New optimization submitted",
        len(w.submissions) == 2
    )

    check(
        "New request has current mission identity",
        w.job.mission_version
        == s.controller.mission_version
    )

    check(
        "New request differs from old identity",
        w.job.mission_version != old_version
    )

    print("\n=== ABORT PROTECTION ===\n")

    check("Abort accepted", s.abort())

    before = physical(s)

    w.reject_pending()

    for _ in range(20):
        s.tick()

    check(
        "Aborted session remains frozen",
        physical(s) == before
    )

    check(
        "Pending result drained after abort",
        not s.get_state()["optimization_pending"]
    )

    check(
        "No candidate after abort",
        not s.get_state()["candidate_pending"]
    )

    check(
        "No activation after abort",
        s.get_state()["route_activations"] == 0
    )

    check(
        "No submissions after abort",
        len(w.submissions) == 2
    )

    check(
        "Aborted session cannot resume",
        not s.resume()
    )

    print("\n=== COMPLETE MISSION ===\n")

    m, worker = fixture()

    for _ in range(3000):

        if m.status != "RUNNING":
            break

        m.tick()

        if worker.job is not None:
            worker.reject_pending()

    # Drain any final outstanding result.
    m.tick()

    state = m.get_state()

    check(
        "Mission completes",
        state["status"] == "SUCCESS"
    )

    check(
        "All mandatory waypoints reached",
        state["reached_waypoints"] == (
            (0.0, 15.0),
            (10.0, 60.0)
        )
    )

    check(
        "Waypoint counter remains correct",
        state["waypoint_count"] == 2
        and state["waypoint_index"] == 2
    )

    check(
        "Deadline respected",
        state["time_s"] <= 300.0 + 1e-9
    )

    check(
        "Battery accounting balanced",
        abs(
            state["battery"][
                "energy_balance_error_wh"
            ]
        ) < 1e-7
    )

    check(
        "Rejected plans never activated",
        state["route_activations"] == 0
    )

    snapshot = m.get_state()

    snapshot["vessel"]["x"] = 99999

    check(
        "Telemetry snapshot isolated",
        m.get_state()["vessel"]["x"] != 99999
    )

    diagnostics = m.get_diagnostics()

    diagnostics["events"].clear()

    check(
        "Diagnostics snapshot isolated",
        len(m.get_diagnostics()["events"]) > 0
    )

    print("\nMission summary:")
    print("Status:", state["status"])
    print("Time [s]:", state["time_s"])
    print("Battery gain [Wh]:", state["battery_gain_wh"])
    print("Final SOC [%]:", state["soc_percent"])
    print("Submissions:", len(worker.submissions))
    print("Activations:", state["route_activations"])

    m.close()

    check(
        "Session closes",
        m.status == "CLOSED"
    )

    print("\n" + "=" * 60)
    print(f"CHECKS PASSED: {sum(results)} / {len(results)}")
    print("=" * 60)

    if not all(results):
        raise SystemExit(1)


if __name__ == "__main__":
    run_tests()
