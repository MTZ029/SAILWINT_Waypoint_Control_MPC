"""Simulation-only offline diagnostics; no changes to route acceptance."""
import csv
import math
from copy import deepcopy
from pathlib import Path
from dataclasses import replace
from async_optimization_worker import WindSnapshot
from future_state_predictor import ActiveNavigation, Leg, predict_future
from safe_route_switching import signature
from coupled_vessel_model_advanced import CoupledVessel
from steady_state_optimizer_advanced import optimize_trim


def compare(actual, predicted):
    a,p=actual.vessel,predicted.vessel
    row={f'{k}_delta':getattr(a.state,k)-getattr(p.state,k) for k in ('x','y','heading','u','v','r')}
    row['heading_wrapped_delta']=(row['heading_delta']+180)%360-180
    row.update(time_delta=a.time-p.time,energy_delta_wh=a.battery.energy_wh-p.battery.energy_wh,
               position_error_m=math.hypot(row['x_delta'],row['y_delta']),
               exact_signature=signature(actual)==signature(predicted),
               progress_match=(actual.index,actual.arrivals,actual.legs,actual.status)==(predicted.index,predicted.arrivals,predicted.legs,predicted.status))
    g,h=actual.guidance,predicted.guidance
    row['guidance_presence_match']=(g is None)==(h is None)
    if g is not None and h is not None:
        for k in ('filtered_slip','heading_reference','next_update'):
            row[k+'_delta']=getattr(g,k)-getattr(h,k)
        row['controller_presence_match']=(g.controller is None)==(h.controller is None)
        if g.controller is not None and h.controller is not None:
            row['integral_delta']=g.controller.integral-h.controller.integral
            row['trim_exact']=g.controller.trim==h.controller.trim
    return row


def replay(active,wind,target):
    # Reproduce the current navigation boundary rule without wall-clock pacing.
    while active.status=='RUNNING' and active.vessel.time<target-1e-9:
        t=active.vessel.time
        boundary=target if target>t+1e-9 else math.inf
        active.step(wind,min(.1,boundary-t))
        if active.status=='RUNNING' and active.vessel.time<=t:
            raise RuntimeError('Stalled replay')
    return active


def main():
    west=WindSnapshot(5.,270.,-30.)
    east=WindSnapshot(5.,270.,30.)
    def shifting(x,y,t): return (east if t>=150 else west)(x,y,t)
    trim=optimize_trim(0,1,west(0,0,0)['wind_speed_mps'],270,initial_soc=80)
    assert trim is not None
    active=ActiveNavigation(CoupledVessel(replace(trim['state'],x=0,y=0),initial_soc=80),
                            (Leg((0,0),(0,1000),1.,True),))
    rows=[]
    for nominal in range(0,241,30):
        while active.vessel.time<nominal-1e-8:
            active.step(west,.1)
            assert active.status=='RUNNING',active.reason
        t=active.vessel.time
        predicted=predict_future(active,west,15.)
        actual=replay(deepcopy(active),west,t+15.)
        row=dict(case='stationary',nominal_submission=nominal,source_time=t,activation_target=t+15.,**compare(actual,predicted))
        rows.append(row)
        print(row)
        if nominal==150:
            actual=replay(deepcopy(active),shifting,t+15.)
            row=dict(case='wind_shift',nominal_submission=nominal,source_time=t,activation_target=t+15.,**compare(actual,predicted))
            rows.append(row); print(row)
    out=Path('data/async_state_diagnostics'); out.mkdir(parents=True,exist_ok=True)
    fields=list(dict.fromkeys(k for row in rows for k in row))
    with (out/'state_comparison.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=fields); w.writeheader(); w.writerows(rows)
    print('Stationary exact matches:',sum(r['exact_signature'] for r in rows if r['case']=='stationary'),'/ 9')
    print('DIAGNOSTIC REPLAY COMPLETE — inspect differences; no acceptance policy changed')

if __name__=='__main__': main()
