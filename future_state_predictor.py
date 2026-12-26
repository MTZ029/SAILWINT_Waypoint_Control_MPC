"""Simulation-only latency compensation using an isolated closed-loop rollout."""
from copy import deepcopy
from dataclasses import dataclass
import math
from waypoint_guidance_advanced import WaypointGuidance
from async_optimization_worker import snapshot

@dataclass(frozen=True)
class Leg:
    start: tuple
    end: tuple
    speed: float
    mandatory: bool = False

class ActiveNavigation:
    def __init__(self, vessel, legs, guidance=None, index=0, arrivals=()):
        self.vessel = vessel
        self.legs = tuple(legs)
        self.index = index
        self.arrivals = list(arrivals)
        self.guidance = guidance
        self.status = 'RUNNING' if index < len(self.legs) else 'SUCCESS'
        self.reason = ''
        if guidance is not None:
            if guidance.vessel is not vessel or index >= len(self.legs):
                raise ValueError('Guidance must own the active vessel and leg')
            leg = self.legs[index]
            if (guidance.start, guidance.end, guidance.speed) != (leg.start, leg.end, leg.speed):
                raise ValueError('Guidance and active leg differ')

    def step(self, wind, dt=.1):
        if not math.isfinite(dt) or not 0 < dt <= .1:
            raise ValueError('Invalid integration step')
        # Consume already reached legs without consuming simulation time.
        while self.status == 'RUNNING':
            leg = self.legs[self.index]
            if self.guidance is None:
                self.guidance = WaypointGuidance(self.vessel, leg.start, leg.end, leg.speed)
            s = self.vessel.state
            before = self.vessel.time
            w = wind(s.x, s.y, before)
            status = self.guidance.step(w['wind_speed_mps'], w['wind_direction_deg'], dt)
            if status == 'FAILED':
                self.status, self.reason = status, self.guidance.reason
                break
            if status == 'SUCCESS':
                if leg.mandatory:
                    self.arrivals.append(leg.end)
                self.index += 1
                self.guidance = None
                if self.index == len(self.legs):
                    self.status = 'SUCCESS'
            if self.vessel.time > before or status != 'SUCCESS':
                break
        return self.status


def predict_future(active, wind, latency, dt=.1):
    if not math.isfinite(latency) or latency < 0 or not math.isfinite(dt) or not 0 < dt <= .1:
        raise ValueError('Invalid prediction horizon or step')
    clone = deepcopy(active)
    target = clone.vessel.time + latency
    while clone.status == 'RUNNING' and clone.vessel.time < target - 1e-9:
        before = clone.vessel.time
        clone.step(wind, min(dt, target-before))
        if clone.status == 'RUNNING' and clone.vessel.time <= before:
            raise RuntimeError('Prediction failed to advance time')
    return clone


def predicted_request(request_id, active, wind, latency, deadline, **settings):
    predicted = predict_future(active, wind, latency)
    if predicted.status != 'RUNNING' or predicted.vessel.time >= deadline:
        return predicted, None
    targets = tuple(leg.end for leg in predicted.legs[predicted.index:] if leg.mandatory)
    if not targets:
        return predicted, None
    return predicted, snapshot(request_id, predicted.vessel, targets, deadline, wind, **settings)
