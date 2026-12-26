from copy import deepcopy
from dataclasses import replace
from time import perf_counter
import math
from async_optimization_worker import WindSnapshot
from coupled_vessel_model_advanced import CoupledVessel
from steady_state_optimizer_advanced import optimize_trim
from waypoint_guidance_advanced import WaypointGuidance
from future_state_predictor import ActiveNavigation, Leg, predict_future, predicted_request


def make_active(wind):
    w = wind(0,0,0)
    trim = optimize_trim(0,1,w['wind_speed_mps'],w['wind_direction_deg'],initial_soc=80)
    assert trim
    v = CoupledVessel(replace(trim['state'],x=0,y=0),initial_soc=80)
    legs = (Leg((0,0),(0,15),1.,True), Leg((0,15),(10,60),1.,True))
    g = WaypointGuidance(v,legs[0].start,legs[0].end,1.)
    a = ActiveNavigation(v,legs,g)
    for _ in range(35):
        assert a.step(wind) == 'RUNNING'
    assert a.guidance.controller is not None
    return a


def signature(a):
    g=a.guidance
    return (a.vessel.state,a.vessel.time,a.vessel.battery.get_summary(),a.index,tuple(a.arrivals),a.status,
            None if g is None else (g.filtered_slip,g.heading_reference,g.next_update,g.controller.integral if g.controller else None))


def reference(a,wind,horizon):
    # Independently advance the existing guidance API and switch legs on arrival.
    b=deepcopy(a); end=b.vessel.time+horizon
    while b.status=='RUNNING' and b.vessel.time<end-1e-9:
        leg=b.legs[b.index]
        if b.guidance is None:
            b.guidance=WaypointGuidance(b.vessel,leg.start,leg.end,leg.speed)
        s=b.vessel.state; w=wind(s.x,s.y,b.vessel.time)
        status=b.guidance.step(w['wind_speed_mps'],w['wind_direction_deg'],min(.1,end-b.vessel.time))
        if status=='FAILED': b.status=status
        if status=='SUCCESS':
            if leg.mandatory: b.arrivals.append(leg.end)
            b.index+=1; b.guidance=None
            if b.index==len(b.legs): b.status='SUCCESS'
    return b


def main():
    for wind in (WindSnapshot(),WindSnapshot(speed=5,center=-30)):
        a=make_active(wind); original=signature(a)
        for h in (0,5,10,15,30,30.05):
            t=perf_counter(); p=predict_future(a,wind,h); elapsed=perf_counter()-t
            r=reference(a,wind,h)
            assert signature(p)==signature(r), (h,signature(p),signature(r))
            assert signature(a)==original
            assert p.vessel is not a.vessel
            if p.guidance: assert p.guidance.vessel is p.vessel
            assert abs(p.vessel.battery.get_summary()['energy_balance_error_wh'])<1e-7
            assert p.status=='RUNNING'
            print(f'horizon={h:5.2f}s prediction={elapsed:.4f}s arrivals={len(p.arrivals)} PASS')
        p,req=predicted_request(1,a,wind,30,300)
        assert p.index==1 and p.arrivals==[(0,15)]
        assert req.targets==((10,60),) and req.state==p.vessel.state and req.time_s==p.vessel.time
        assert req.energy_wh==p.vessel.battery.energy_wh
        p,req=predicted_request(2,a,wind,120,300)
        assert p.status=='SUCCESS' and req is None
        assert signature(a)==original
        print('Waypoint transition, completion, request and isolation: PASSED')
    for h in (-1,float('nan'),float('inf')):
        try: predict_future(a,wind,h)
        except ValueError: pass
        else: raise AssertionError('Invalid horizon accepted')
    print('ALL FUTURE STATE PREDICTION TESTS PASSED')

if __name__=='__main__': main()
