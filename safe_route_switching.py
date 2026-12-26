"""Simulation-only route acceptance. Full rollout is blocking; run off navigation loop."""
from copy import deepcopy
from dataclasses import dataclass
import math
from future_state_predictor import ActiveNavigation, Leg
from waypoint_guidance_advanced import WaypointGuidance
from numerical_state_equivalence import equivalent_signatures

@dataclass(frozen=True)
class Policy:
    max_late_s: float = 2.
    position_m: float = 3.
    heading_deg: float = 15.
    velocity_mps: float = .3
    yaw_rad_s: float = .1
    energy_wh: float = 1.
    minimum_energy_wh: float = 0.


def signature(a):
    g=a.guidance
    return (a.vessel.state,a.vessel.time,a.vessel.battery.energy_wh,a.legs,a.index,tuple(a.arrivals),a.status,
            None if g is None else (g.filtered_slip,g.heading_reference,g.next_update,None if g.controller is None else g.controller.integral))


def remaining(a):
    return tuple(l.end for l in a.legs[a.index:] if l.mandatory)


def prepare(active, predicted, request, result, wind, mission_version, expected_version, policy=Policy()):
    """Return a decision without mutating active. Caller owns mission/request identity."""
    def reject(reason,status='REJECT'):
        return dict(status=status,reason=reason)
    if mission_version != expected_version or result.get('request_id') != request.request_id:
        return reject('Identity mismatch')
    if active.status!='RUNNING' or predicted.status!='RUNNING': return reject('Inactive mission')
    if result.get('status')!='FEASIBLE' or not result.get('plan'): return reject('No feasible result')
    if result.get('snapshot_time')!=request.time_s or predicted.vessel.time!=request.time_s or predicted.vessel.state!=request.state or predicted.vessel.battery.energy_wh!=request.energy_wh:
        return reject('Snapshot mismatch')
    t=active.vessel.time; late=t-request.time_s
    if late < -1e-8: return reject('Await predicted activation time','DEFER')
    if late>policy.max_late_s or t>=request.deadline: return reject('Expired result')
    if tuple(active.arrivals)!=tuple(predicted.arrivals) or remaining(active)!=request.targets or remaining(predicted)!=request.targets:
        return reject('Waypoint progress mismatch')
    s=active.vessel.state; p=request.state; energy=active.vessel.battery.energy_wh
    errors=(math.dist((s.x,s.y),(p.x,p.y)),abs((s.heading-p.heading+180)%360-180),math.hypot(s.u-p.u,s.v-p.v),abs(s.r-p.r),abs(energy-request.energy_wh))
    limits=(policy.position_m,policy.heading_deg,policy.velocity_mps,policy.yaw_rad_s,policy.energy_wh)
    if any(not math.isfinite(x) or x>lim for x,lim in zip(errors,limits)): return reject('State mismatch')
    if energy<=policy.minimum_energy_wh: return reject('Insufficient battery')
    plan=result['plan']; legs=[]; pos=(s.x,s.y)
    try:
        if not math.isfinite(plan['arrival_time']) or plan['arrival_time']>request.deadline: return reject('Predicted deadline violation')
        for seg in plan['segments']:
            end=tuple(seg['end']); speed=seg['speed']; mandatory=seg['mandatory_arrival']
            if len(end)!=2 or not all(map(math.isfinite,end)) or speed not in request.speeds or type(mandatory) is not bool: return reject('Invalid segment')
            if math.dist(pos,end)<1e-9: return reject('Degenerate segment')
            legs.append(Leg(pos,end,speed,mandatory)); pos=end
    except (KeyError,TypeError,ValueError): return reject('Malformed plan')
    if not legs or not legs[-1].mandatory or tuple(l.end for l in legs if l.mandatory)!=request.targets: return reject('Mandatory route mismatch')
    # Copy active controller memory, force a new trim at the next integration step.
    candidate=deepcopy(active); old=candidate.guidance; candidate.legs=tuple(legs); candidate.index=0
    first=legs[0]; g=WaypointGuidance(candidate.vessel,first.start,first.end,first.speed)
    if old is not None:
        g.filtered_slip=old.filtered_slip; g.heading_reference=old.heading_reference; g.controller=old.controller
    g.next_update=candidate.vessel.time; candidate.guidance=g
    trial=deepcopy(candidate)
    try:
        while trial.status=='RUNNING' and trial.vessel.time<request.deadline-1e-8:
            before=trial.vessel.time
            trial.step(wind,min(.1,request.deadline-before))
            if trial.vessel.battery.energy_wh<policy.minimum_energy_wh: return reject('Battery reserve violated')
            if trial.status=='RUNNING' and trial.vessel.time<=before: return reject('Rollout stalled')
    except (ValueError,RuntimeError,ArithmeticError) as exc: return reject('Rollout error: '+str(exc))
    if trial.status!='SUCCESS' or tuple(trial.arrivals)!=tuple(active.arrivals)+request.targets: return reject('Rollout infeasible')
    return dict(status='ACCEPT',reason='',signature=signature(active),candidate=candidate,mission_version=mission_version,request_id=request.request_id,arrival_time=trial.vessel.time,final_energy_wh=trial.vessel.battery.energy_wh,errors=errors)



def activate(active, decision, mission_version, request_id):
    """Atomic simulation-only activation with numerical equivalence."""

    if decision.get('status') != 'ACCEPT':
        return False

    if decision['mission_version'] != mission_version:
        return False

    if decision['request_id'] != request_id:
        return False

    if not equivalent_signatures(
        signature(active),
        decision['signature']
    ):
        return False

    candidate = decision['candidate']
    g = candidate.guidance

    # Preserve the actual vessel and battery history.
    g = deepcopy(g)
    g.vessel = active.vessel

    if g.controller is not None:
        g.controller.vessel = active.vessel

    active.legs = candidate.legs
    active.index = 0
    active.guidance = g

    return True

