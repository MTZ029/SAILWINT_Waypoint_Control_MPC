"""Simulation-only geographic mission preparation. No MAVLink or thread ownership."""
from dataclasses import dataclass, replace
import math
from copy import deepcopy
from coordinate_transform import LocalCoordinateFrame
from async_optimization_worker import WindSnapshot
from coupled_vessel_model_advanced import CoupledVessel
from steady_state_optimizer_advanced import optimize_trim
from net_energy_segment_advanced import HybridSegmentEvaluator
from net_energy_route_planner_advanced import TransitionAwareRoutePlanner
from future_state_predictor import Leg, ActiveNavigation


def number(name, value, low, high=math.inf):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'Invalid {name}: {value!r}')
    return float(value)


def gps(point):
    lat, lon = point
    return number('latitude', lat, -89, 89), number('longitude', lon, -180, 180)


@dataclass(frozen=True)
class MissionConfig:
    origin: tuple
    waypoints: tuple
    deadline_s: float
    wind: WindSnapshot
    initial_soc: float = 80.0
    initial_speed_mps: float = 1.0

    def __post_init__(self):
        object.__setattr__(self, 'origin', gps(self.origin))
        if abs(self.origin[0]) >= 89:
            raise ValueError('Unsupported origin latitude')
        object.__setattr__(self, 'waypoints', tuple(gps(p) for p in self.waypoints))
        if not self.waypoints:
            raise ValueError('Empty mission')
        number('deadline', self.deadline_s, 0)
        if self.deadline_s <= 10:
            raise ValueError('Deadline must exceed reserve of 10 seconds')
        number('SOC', self.initial_soc, 0, 100)
        number('initial speed', self.initial_speed_mps, .5, 2)
        if not isinstance(self.wind, WindSnapshot) or self.wind.center is not None:
            raise ValueError('Only uniform manual WindSnapshot supported')
        number('wind speed', self.wind.speed, 0)
        number('wind direction', self.wind.direction, 0, 360)
        self.local_targets()

    def local_targets(self):
        frame = LocalCoordinateFrame(*self.origin)
        targets = tuple(frame.gps_to_local(*p) for p in self.waypoints)
        previous = (0., 0.)
        for target in targets:
            if math.dist(previous, target) <= 1e-6:
                raise ValueError('Duplicate consecutive position or origin waypoint')
            previous = target
        return targets


@dataclass(frozen=True)
class PreparedMission:
    config: MissionConfig
    vessel: CoupledVessel
    legs: tuple
    predicted_net_energy_wh: float


def prepare_mission(config):
    """Potentially expensive: call outside the MAVLink loop."""
    if not isinstance(config, MissionConfig):
        raise TypeError('Expected MissionConfig')
    targets = config.local_targets()
    x, y = targets[0]
    course = math.degrees(math.atan2(x, y)) % 360
    wind = config.wind(0., 0., 0.)
    trim = optimize_trim(course, config.initial_speed_mps, wind['wind_speed_mps'], wind['wind_direction_deg'], initial_soc=config.initial_soc)
    if trim is None:
        raise RuntimeError('No feasible initial trim')
    vessel = CoupledVessel(replace(trim['state'], x=0., y=0.), initial_soc=config.initial_soc)
    planner = TransitionAwareRoutePlanner(HybridSegmentEvaluator(config.wind, samples=2, horizon=30.), speeds=(.5, 1., 2.), beam_width=3, detour_fraction=.25)
    plan = planner.solve(vessel, targets, config.deadline_s-10.)
    if not plan or not plan.get('segments'):
        raise RuntimeError('No feasible initial route within deadline reserve')
    legs = tuple(Leg(tuple(s['start']), tuple(s['end']), s['speed'], s['mandatory_arrival']) for s in plan['segments'])
    if tuple(l.end for l in legs if l.mandatory) != targets:
        raise RuntimeError('Planner changed mandatory waypoint sequence')
    # Convert predicted physical segment starts into
    # continuous nominal route geometry.
    normalized = []
    previous = (0., 0.)

    for index, leg in enumerate(legs):

        if not all(math.isfinite(z) for z in
                   (*leg.start, *leg.end, leg.speed)):
            raise RuntimeError(f"Nonfinite leg {index}")

        if leg.speed <= 0 or type(leg.mandatory) is not bool:
            raise RuntimeError(f"Invalid leg metadata {index}")

        if math.dist(leg.start, leg.end) <= 1e-9:
            raise RuntimeError(f"Degenerate original leg {index}")

        gap = math.dist(previous, leg.start)

        print(
            f"LEG {index}: nominal correction = {gap:.6f} m",
            flush=True
        )

        if math.dist(previous, leg.end) <= 1e-9:
            raise RuntimeError(f"Degenerate normalized leg {index}")

        normalized.append(
            Leg(previous, leg.end, leg.speed, leg.mandatory)
        )

        previous = leg.end

    legs = tuple(normalized)

    if not legs[-1].mandatory:
        raise RuntimeError('Final waypoint not mandatory')
    energy = plan['energy_wh']
    if not math.isfinite(energy):
        raise RuntimeError('Invalid predicted energy')
    # Construct a fresh vessel so planner-side mutations cannot leak into execution.
    vessel = CoupledVessel(replace(trim['state'], x=0., y=0.), initial_soc=config.initial_soc)
    # Independently validate the normalized route using
    # the same navigation implementation as the controller.
    validation = ActiveNavigation(deepcopy(vessel), legs)

    initial_energy = validation.vessel.battery.energy_wh
    limit = config.deadline_s - 10.0

    while validation.status == "RUNNING":

        before = validation.vessel.time
        remaining = limit - before

        if remaining <= 1e-9:
            raise RuntimeError(
                "Normalized route exceeds deadline reserve"
            )

        validation.step(
            config.wind,
            min(0.1, remaining)
        )

        if (validation.status == "RUNNING"
                and validation.vessel.time <= before):
            raise RuntimeError(
                "Normalized route failed to advance time"
            )

    if validation.status != "SUCCESS":
        raise RuntimeError(
            f"Normalized route failed: {validation.reason}"
        )

    if tuple(validation.arrivals) != targets:
        raise RuntimeError(
            "Normalized route changed mandatory arrivals"
        )

    validated_energy = (
        initial_energy - validation.vessel.battery.energy_wh
    )

    if not math.isfinite(validated_energy):
        raise RuntimeError("Invalid normalized route energy")

    print(f"Original planner energy [Wh]: {energy}", flush=True)
    print(f"Normalized net consumption [Wh]: {validated_energy}",
          flush=True)
    print(f"Normalized mission time [s]: {validation.vessel.time}",
          flush=True)
    print(f"Normalized arrivals: {len(validation.arrivals)}",
          flush=True)

    return PreparedMission(
        config, vessel, legs, validated_energy
    )
