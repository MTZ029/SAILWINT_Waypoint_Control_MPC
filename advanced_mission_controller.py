
"""Incremental advanced vessel mission lifecycle.

Simulation only. Single-owner execution.
Asynchronous optimization is integrated separately.
"""

import math
from copy import deepcopy
from dataclasses import asdict

from future_state_predictor import ActiveNavigation, Leg
from forecast_revision import ForecastRevisionTracker


class AdvancedMissionController:

    TERMINAL = ("SUCCESS", "FAILED", "ABORTED")

    def __init__(self):
        self._active = None
        self._forecast = None
        self._deadline = None
        self._initial_energy = None

        self.status = "IDLE"
        self.reason = ""
        self.mission_version = 0

    def start(self, vessel, legs, wind, deadline):

        if self.status == "CLOSED":
            raise RuntimeError("Controller closed")

        if self.status in ("RUNNING", "PAUSED"):
            raise RuntimeError("Mission already active")

        legs = tuple(deepcopy(tuple(legs)))

        if not legs:
            raise ValueError("Empty route")

        if not math.isfinite(deadline) or deadline <= vessel.time:
            raise ValueError("Invalid deadline")

        if not math.isfinite(vessel.time) or vessel.time < 0:
            raise ValueError("Invalid vessel time")

        for leg in legs:

            if not isinstance(leg, Leg):
                raise TypeError("Expected Leg")

            if len(leg.start) != 2 or len(leg.end) != 2:
                raise ValueError("Invalid route geometry")

            if not all(
                math.isfinite(x)
                for x in (*leg.start, *leg.end)
            ):
                raise ValueError("Invalid route coordinates")

            if math.dist(leg.start, leg.end) <= 1e-9:
                raise ValueError("Degenerate leg")

            if not math.isfinite(leg.speed) or leg.speed <= 0:
                raise ValueError("Invalid reference speed")

            if type(leg.mandatory) is not bool:
                raise ValueError("Invalid waypoint flag")

        if not legs[-1].mandatory:
            raise ValueError("Final waypoint must be mandatory")

        for first, second in zip(legs, legs[1:]):

            if math.dist(first.end, second.start) > 1e-8:
                raise ValueError("Discontinuous route")

        position = (vessel.state.x, vessel.state.y)

        if math.dist(position, legs[0].start) > 1e-8:
            raise ValueError("Route start differs from vessel position")

        forecast = ForecastRevisionTracker()
        forecast.update(wind, vessel.time)

        active = ActiveNavigation(
            deepcopy(vessel),
            legs
        )

        self._active = active
        self._forecast = forecast
        self._deadline = float(deadline)

        self._initial_energy = (
            active.vessel.battery.energy_wh
        )

        self.mission_version += 1
        self.status = "RUNNING"
        self.reason = ""

        return self.get_state()

    def update_wind(self, wind):

        if self.status not in ("RUNNING", "PAUSED"):
            raise RuntimeError("No active mission")

        return self._forecast.update(
            wind,
            self._active.vessel.time
        )

    def _finish(self, status, reason=""):

        self.status = status
        self.reason = reason

        self._active.status = status
        self._active.reason = reason

        self.mission_version += 1

    def tick(self, dt=0.1):

        if not math.isfinite(dt) or not 0 < dt <= 0.1:
            raise ValueError("Invalid integration step")

        if self.status != "RUNNING":
            return self.get_state()

        active = self._active
        before = active.vessel.time

        remaining = self._deadline - before

        if remaining <= 1e-9:
            self._finish("FAILED", "Mission deadline reached")
            return self.get_state()

        try:

            active.step(
                self._forecast.current.snapshot,
                min(dt, remaining)
            )

        except Exception as exc:

            self._finish(
                "FAILED",
                f"Navigation error: {exc!r}"
            )

            return self.get_state()

        if active.status in ("SUCCESS", "FAILED"):

            self._finish(
                active.status,
                active.reason
            )

        elif active.vessel.time >= self._deadline - 1e-9:

            self._finish(
                "FAILED",
                "Mission deadline reached"
            )

        elif active.vessel.time <= before:

            self._finish(
                "FAILED",
                "Navigation failed to advance time"
            )

        return self.get_state()

    def pause(self):

        if self.status != "RUNNING":
            return False

        self.status = "PAUSED"

        # Invalidate pre-pause optimization identities.
        self.mission_version += 1

        return True

    def resume(self):

        if self.status != "PAUSED":
            return False

        self.status = "RUNNING"
        self.mission_version += 1

        return True

    def abort(self):

        if self.status not in ("RUNNING", "PAUSED"):
            return False

        self._finish(
            "ABORTED",
            "Mission cancelled"
        )

        return True

    def identity_is_current(self, mission_version):

        return (
            self.status == "RUNNING"
            and type(mission_version) is int
            and mission_version == self.mission_version
        )

    def get_state(self):

        result = dict(
            simulation_only=True,
            status=self.status,
            reason=self.reason,
            mission_version=self.mission_version
        )

        if self._active is None:
            return result

        active = self._active
        vessel = active.vessel
        battery = vessel.battery

        remaining_legs = active.legs[active.index:]

        targets = tuple(
            leg.end
            for leg in active.legs
            if leg.mandatory
        )

        result.update(
            time_s=vessel.time,
            deadline_s=self._deadline,
            vessel=asdict(vessel.state),
            speed_mps=math.hypot(
                vessel.state.u,
                vessel.state.v
            ),
            soc_percent=battery.soc,
            energy_wh=battery.energy_wh,
            battery_gain_wh=(
                battery.energy_wh - self._initial_energy
            ),
            battery=battery.get_summary(),
            waypoint_count=len(targets),
            waypoint_index=len(active.arrivals),
            reached_waypoints=tuple(active.arrivals),
            remaining_route=tuple(
                leg.end for leg in remaining_legs
            ),
            forecast_revision=(
                self._forecast.current.revision
            )
        )

        return deepcopy(result)

    def close(self):

        if self.status == "CLOSED":
            return

        self.abort()

        self.status = "CLOSED"
        self.mission_version += 1
