
"""Simulation-only incremental Method E session.

Single-owner execution.
The caller owns the optimization worker.
"""

import math
from copy import deepcopy

from advanced_mission_controller import AdvancedMissionController
from async_mpc_supervisor import AsyncMPCSupervisor
from energy_aware_acceptance import EnergyAcceptancePolicy


class AdvancedMPCSession:

    def __init__(
        self,
        worker,
        interval=30.0,
        latency=15.0,
        threshold_wh=0.05,
        **settings
    ):

        self.worker = worker
        self.interval = interval
        self.latency = latency

        self.energy_policy = EnergyAcceptancePolicy(
            minimum_improvement_wh=threshold_wh
        )

        self.settings = dict(
            speeds=(0.5, 1.0, 2.0),
            beam_width=3,
            detour_fraction=0.25,
            samples=2,
            horizon=30.0,
            reserve=10.0,
            adaptive_latency=True
        )

        self.settings.update(settings)

        self.settings["energy_policy"] = (
            self.energy_policy
        )

        self.controller = AdvancedMissionController()

        self.supervisor = None
        self._targets = ()
        self._wind = None
        self._started = False

    @property
    def status(self):

        return self.controller.status

    def start(self, vessel, legs, wind, deadline):

        if self._started:
            raise RuntimeError(
                "Create a new session for a new mission"
            )

        legs = tuple(legs)

        supervisor = AsyncMPCSupervisor(
            self.worker,
            deadline,
            interval=self.interval,
            latency=self.latency,
            **self.settings
        )

        self.controller.start(
            vessel,
            legs,
            wind,
            deadline
        )

        self._targets = tuple(
            leg.end
            for leg in legs
            if leg.mandatory
        )

        self._wind = wind
        self.supervisor = supervisor
        self._started = True

        return self.get_state()

    def update_wind(self, wind):

        revision = self.controller.update_wind(wind)

        self._wind = wind

        return revision

    def _supervise(self):

        if self.supervisor is None:
            return

        active = self.controller._active

        if active is None:
            return

        # Prevent submissions and activations while
        # paused or in a terminal mission state.
        if self.status != "RUNNING":

            original_status = active.status

            active.status = self.status

            try:

                self.supervisor.tick(
                    active,
                    self._wind,
                    self.controller.mission_version
                )

            finally:

                active.status = original_status

        else:

            self.supervisor.tick(
                active,
                self._wind,
                self.controller.mission_version
            )

    def _integration_step(self, dt):

        active = self.controller._active
        supervisor = self.supervisor

        t = active.vessel.time

        boundary = self.controller._deadline

        if supervisor.pending is not None:

            activation = supervisor.pending[2]

            if activation > t + 1e-9:
                boundary = min(
                    boundary,
                    activation
                )

        if supervisor.candidate is not None:

            activation = supervisor.candidate[
                "activation_time"
            ]

            if activation > t + 1e-9:
                boundary = min(
                    boundary,
                    activation
                )

        return min(dt, boundary - t)

    def _verify_arrivals(self):

        active = self.controller._active

        arrivals = tuple(active.arrivals)

        expected = self._targets[:len(arrivals)]

        if arrivals != expected:

            self.controller._finish(
                "FAILED",
                "Mandatory waypoint sequence mismatch"
            )

        elif (
            self.status == "SUCCESS"
            and arrivals != self._targets
        ):

            self.controller._finish(
                "FAILED",
                "Incomplete mandatory waypoint sequence"
            )

    def tick(self, dt=0.1):

        if not math.isfinite(dt) or not 0 < dt <= 0.1:
            raise ValueError("Invalid timestep")

        if self.status in ("IDLE", "CLOSED"):
            return self.get_state()

        try:

            self._supervise()

            if self.status == "RUNNING":

                step = self._integration_step(dt)

                if step <= 0:

                    self.controller._finish(
                        "FAILED",
                        "Invalid integration boundary"
                    )

                else:

                    self.controller.tick(step)

                    self._verify_arrivals()

                if self.status != "RUNNING":
                    self._supervise()

        except Exception as exc:

            if self.status in ("RUNNING", "PAUSED"):

                self.controller._finish(
                    "FAILED",
                    f"MPC session error: {exc!r}"
                )

            else:
                raise

        return self.get_state()

    def pause(self):

        changed = self.controller.pause()

        if changed and self.supervisor is not None:

            self.supervisor.candidate = None

        return changed

    def resume(self):

        return self.controller.resume()

    def abort(self):

        changed = self.controller.abort()

        if changed and self.supervisor is not None:

            self.supervisor.candidate = None

        return changed

    def get_state(self):

        state = self.controller.get_state()

        if self._wind is not None and "vessel" in state:
            vessel = state["vessel"]
            state["wind_sample"] = dict(self._wind(vessel["x"], vessel["y"], state["time_s"]))

        state["waypoint_count"] = len(
            self._targets
        )

        state["mandatory_waypoints"] = (
            self._targets
        )

        state["energy_threshold_wh"] = (
            self.energy_policy.minimum_improvement_wh
        )

        if self.supervisor is None:

            state.update(
                supervisor_state="IDLE",
                optimization_pending=False,
                candidate_pending=False,
                route_activations=0,
                energy_rejections=0
            )

            return deepcopy(state)

        supervisor = self.supervisor

        events = supervisor.events

        history = supervisor.energy_history

        state.update(

            supervisor_state=supervisor.state,
            prediction_horizon_s=supervisor.prediction_horizon,
            adaptive_latency=supervisor.latency_estimator is not None,

            optimization_pending=(
                supervisor.pending is not None
            ),

            candidate_pending=(
                supervisor.candidate is not None
            ),

            route_activations=sum(
                event["status"] == "ACCEPTED"
                for event in events
            ),

            energy_rejections=sum(
                row.get("identity_valid", False)
                and row.get("revision_valid", False)
                and row.get("timing_valid", False)
                and not row.get("accepted", False)
                for row in history
            )
        )

        return deepcopy(state)

    def get_diagnostics(self):

        if self.supervisor is None:

            return dict(
                events=[],
                energy_history=[],
                latency_history=[]
            )

        return deepcopy(dict(
            events=self.supervisor.events,
            energy_history=self.supervisor.energy_history,
            latency_history=self.supervisor.latency_history
        ))

    def close(self):

        self.abort()

        self.controller.close()

        # Worker shutdown is intentionally managed
        # externally. It may involve blocking cleanup.
