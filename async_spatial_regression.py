"""Simulation only. Method D with causal persistence forecasts and paced execution."""
import argparse
import csv
import math
from dataclasses import replace
from pathlib import Path
from time import perf_counter
from collections import Counter
from async_optimization_worker import WindSnapshot
from async_planning_pipeline import PlanningPipeline
from future_state_predictor import ActiveNavigation, Leg
from continuous_async_navigation_v2 import execute_navigation
from coupled_vessel_model_advanced import CoupledVessel
from steady_state_optimizer_advanced import optimize_trim
from net_energy_route_planner_advanced import TransitionAwareRoutePlanner
from net_energy_segment_advanced import HybridSegmentEvaluator
from net_energy_spatial_validation import TARGETS, DEADLINE


def forecast(scenario,t):
    return WindSnapshot(5.,270.,30. if scenario=='shifting_field' and t>=150 else -30.)


def save(path,rows):
    if not rows: return
    with path.open('w',newline='',encoding='utf-8') as f:
        fields=list(dict.fromkeys(k for row in rows for k in row))
        writer=csv.DictWriter(f,fieldnames=fields); writer.writeheader(); writer.writerows(rows)


def run(scenario,latency):
    def actual(x,y,t): return forecast(scenario,t)(x,y,t)
    initial=optimize_trim(0,1,5+3*math.exp(-(30/35)**2),270,initial_soc=80)['state']
    vessel=CoupledVessel(replace(initial,x=0,y=0),initial_soc=80)
    battery=vessel.battery
    planner=TransitionAwareRoutePlanner(HybridSegmentEvaluator(forecast(scenario,0),samples=2,horizon=30),speeds=(.5,1,2),beam_width=3,detour_fraction=.25)
    print('Initial planning:',scenario,flush=True)
    tick=perf_counter(); plan=planner.solve(vessel,TARGETS,DEADLINE-10); initial_s=perf_counter()-tick
    if not plan: raise RuntimeError('No initial feasible plan')
    legs=tuple(Leg(tuple(s['start']),tuple(s['end']),s['speed'],s['mandatory_arrival']) for s in plan['segments'])
    assert tuple(l.end for l in legs if l.mandatory)==TARGETS
    active=ActiveNavigation(vessel,legs)
    print('Starting paced mission:',scenario,'initial solve seconds:',initial_s,flush=True)
    with PlanningPipeline() as worker:
        result=execute_navigation(active,actual,worker,DEADLINE,interval=30.,latency=latency,forecast_at=lambda t:forecast(scenario,t),speeds=(.5,1.,2.),beam_width=3,detour_fraction=.25,samples=2,horizon=30.,reserve=10.)
        tick=perf_counter()
    shutdown=perf_counter()-tick
    out=Path('data/async_spatial_regression')/scenario; out.mkdir(parents=True,exist_ok=True)
    for key in ('steps','events','arrivals'): save(out/(key+'.csv'),result[key])
    b=result['battery']; steps=result['steps']; counts=Counter(e['status'] for e in result['events'])
    row=dict(scenario=scenario,method='D',status=result['status'],reason=result['reason'],time_s=result['time_s'],net_wh=result['net_wh'],soc_percent=b['soc_percent'],arrivals=len(result['arrivals']),max_arrival_error_m=max((a['error_m'] for a in result['arrivals']),default=None),initial_solve_s=initial_s,initial_predicted_wh=plan['energy_wh'],submitted=counts['SUBMITTED'],ready=counts['READY'],accepted=counts['ACCEPTED'],rejected=counts['REJECTED'],errors=counts['ERROR'],planning_steps=sum(s['supervisor_state']=='PLANNING' and s['dt']>0 for s in steps),max_compute_s=max((s['compute_seconds'] for s in steps),default=0),overruns=sum(s['compute_seconds']>.1 for s in steps),max_lateness_s=max((s['start_lateness_seconds'] for s in steps),default=0),wall_s=result['wall_seconds'],shutdown_s=shutdown,balance_error_wh=b['energy_balance_error_wh'],latency_s=latency)
    save(out/'summary.csv',[row]); print(row,flush=True)
    checks=dict(mission=result['status']=='SUCCESS',waypoints=tuple(active.arrivals)==TARGETS and len(result['arrivals'])==len(TARGETS) and all(a['error_m']<=2 for a in result['arrivals']),deadline=result['time_s']<=DEADLINE+1e-7,battery=abs(b['energy_balance_error_wh'])<1e-7 and 0<=b['soc_percent']<=100 and math.isclose(result['net_wh'],800-b['remaining_energy_wh'],abs_tol=1e-7),identity=active.vessel is vessel and vessel.battery is battery,activation=counts['ACCEPTED']>=1,concurrency=row['planning_steps']>0,steps=all(0<=s['dt']<=.1+1e-8 for s in steps),pacing=result['wall_seconds']>=result['simulation_seconds']-.15,errors=counts['ERROR']==0)
    print('Checks:',checks,flush=True)
    return row,all(checks.values())


if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('--scenario',choices=['stationary_field','shifting_field','both'],default='stationary_field'); p.add_argument('--latency',type=float,default=15.); a=p.parse_args()
    if not 0<a.latency<30: p.error('latency must be between 0 and 30 seconds')
    assert forecast('shifting_field',149.9).center==-30 and forecast('shifting_field',150).center==30
    rows=[]; passed=True
    for scenario in ('stationary_field','shifting_field') if a.scenario=='both' else (a.scenario,):
        row,ok=run(scenario,a.latency); rows.append(row); passed &= ok
    save(Path('data/async_spatial_regression')/('comparison_'+a.scenario+'.csv'),rows)
    print('ALL ASYNC SPATIAL REGRESSION CHECKS PASSED' if passed else 'ASYNC SPATIAL REGRESSION REQUIRES REVIEW',flush=True)
    raise SystemExit(0 if passed else 1)
