"""Simulation-only matched-controller spatial comparison. No existing files changed."""
import argparse
import csv
import math
from dataclasses import replace
from pathlib import Path
from time import perf_counter
from coupled_vessel_model import CoupledVessel
from steady_state_optimizer import optimize_trim
from waypoint_guidance_v4 import WaypointGuidance
from net_energy_segment_v2 import HybridSegmentEvaluator
from net_energy_route_planner_v2 import TransitionAwareRoutePlanner
from net_energy_mpc_controller_v2 import execute_mpc
from net_energy_spatial_validation import TARGETS, DEADLINE


def execute_fixed(plan, vessel, wind):
    initial = vessel.battery.energy_wh
    arrivals = []
    status, reason = 'SUCCESS', ''
    if plan is None:
        status, reason = 'FAILED', 'No initial plan'
    else:
        for seg in plan['segments']:
            g = WaypointGuidance(vessel, seg['start'], seg['end'], seg['speed'])
            while g.status == 'RUNNING' and vessel.time < DEADLINE-1e-8:
                s = vessel.state
                w = wind(s.x, s.y, vessel.time)
                g.step(w['wind_speed_mps'], w['wind_direction_deg'], min(.1, DEADLINE-vessel.time))
            if g.status != 'SUCCESS':
                status, reason = 'FAILED', g.reason or 'Deadline reached'
                break
            if seg['mandatory_arrival']:
                arrivals.append(dict(target=seg['end'], error_m=math.dist((vessel.state.x,vessel.state.y),seg['end']), time_s=vessel.time))
    if status == 'SUCCESS' and tuple(a['target'] for a in arrivals) != TARGETS:
        status, reason = 'FAILED', 'Mandatory arrival mismatch'
    return dict(status=status, reason=reason, arrivals=arrivals, time_s=vessel.time,
                actual_energy_wh=initial-vessel.battery.energy_wh, battery=vessel.battery.get_summary())


def run(scenarios, methods):
    out = Path('data/net_energy_spatial_validation_v3')
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    initial = optimize_trim(0,1,5+3*math.exp(-(30/35)**2),270,initial_soc=80)['state']
    for scenario in scenarios:
        def actual(x,y,t):
            center = 30 if scenario=='shifting_field' and t>=150 else -30
            return dict(wind_speed_mps=5+3*math.exp(-((x-center)/35)**2),wind_direction_deg=270)
        for method in methods:
            vessel = CoupledVessel(replace(initial,x=0,y=0),initial_soc=80)
            start = perf_counter()
            predicted = None
            print('Starting',scenario,method,flush=True)
            provider = lambda x,y,t: actual(x,y,vessel.time if method=='C' else 0)
            planner = TransitionAwareRoutePlanner(HybridSegmentEvaluator(provider,samples=2,horizon=30),speeds=(.5,1,2),beam_width=3,detour_fraction=.25)
            if method == 'C':
                result = execute_mpc(planner,vessel,TARGETS,actual,DEADLINE,interval=30,reserve=10)
                times = [s['solve_seconds'] for s in result['solves']]
                if result['solves']: predicted = result['solves'][0]['predicted_energy_wh']
            else:
                tick = perf_counter()
                if method == 'A':
                    plan = dict(segments=[dict(start=a,end=b,speed=1.,mandatory_arrival=True) for a,b in zip(((0,0),)+TARGETS,TARGETS)])
                    times = []
                else:
                    plan = planner.solve(vessel,TARGETS,DEADLINE-10)
                    times = [perf_counter()-tick]
                    if plan: predicted = plan['energy_wh']
                result = execute_fixed(plan,vessel,actual)
            b = result['battery']; arrivals = result['arrivals']
            assert abs(b['energy_balance_error_wh'])<1e-7
            assert 0<=b['soc_percent']<=100 and result['time_s']<=DEADLINE+1e-7
            assert math.isclose(result['actual_energy_wh'],800-b['remaining_energy_wh'],abs_tol=1e-7)
            if result['status']=='SUCCESS':
                assert tuple(a['target'] for a in arrivals)==TARGETS
                assert all(a['error_m']<=2 for a in arrivals)
            row = dict(scenario=scenario,method=method,status=result['status'],reason=result['reason'],time_s=result['time_s'],net_wh=result['actual_energy_wh'],soc_percent=b['soc_percent'],generated_wh=b['generated_energy_wh'],motor_wh=b['motor_energy_wh'],aux_wh=b['auxiliary_energy_wh'],losses_wh=b['battery_losses_wh'],arrivals=len(arrivals),max_arrival_error_m=max((a['error_m'] for a in arrivals),default=None),solves=len(times),max_solve_s=max(times,default=0),total_solve_s=sum(times),solves_over_30s=sum(t>30 for t in times),initial_predicted_wh=predicted,initial_prediction_difference_wh=result['actual_energy_wh']-predicted if predicted is not None else None,wall_s=perf_counter()-start)
            rows.append(row); print(row,flush=True)
            # Persist after each completed experiment, including failures.
            with (out/'comparison.csv').open('w',newline='',encoding='utf-8') as f:
                writer=csv.DictWriter(f,fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    print('Consistency checks passed; inspect mission status and runtime.',out/'comparison.csv',flush=True)
    return rows

def validate(rows):
    references = {
        ('stationary_field','A'): (244.1,-2.673864960291098,0),
        ('stationary_field','B'): (447.8,-5.7885856886401825,1),
        ('stationary_field','C'): (437.2,-5.281209606599418,16),
        ('shifting_field','A'): (244.1,-5.576550313492476,0),
        ('shifting_field','B'): (427.4,-1.4728542369878141,1),
        ('shifting_field','C'): (311.3,-6.966676622249793,12),
    }
    passed = True
    print('\nREGRESSION AGAINST PREVIOUS MISSIONS')
    for r in rows:
        t,e,n=references[r['scenario'],r['method']]
        de=abs(r['net_wh']-e); dt=abs(r['time_s']-t)
        ok=(r['status']=='SUCCESS' and r['arrivals']==2 and
            r['max_arrival_error_m']<=2 and de<=1e-6 and dt<=1e-5 and r['solves']==n)
        passed &= ok
        print(r['scenario'],r['method'],'PASS' if ok else 'REVIEW',
              f'energy error={de:.9g} Wh, time error={dt:.9g} s, max solve={r["max_solve_s"]:.3f} s, over 30 s={r["solves_over_30s"]}')
    print('NUMERICAL REGRESSION PASSED' if passed else 'NUMERICAL REGRESSION REQUIRES REVIEW')
    mpc=[r for r in rows if r['method']=='C']
    if mpc:
        print('MPC timing:',sum(r['solves_over_30s'] for r in mpc),'solves over 30 s out of',sum(r['solves'] for r in mpc))
    if not passed: raise SystemExit(1)


def optimized_run(scenarios, methods):
    from contextlib import ExitStack
    from unittest.mock import patch
    import propeller_model_v3 as prop
    import limited_propeller_v2 as limited
    import steady_state_optimizer_v2 as trim
    replacements = {
        'steady_state_optimizer_v2.solve_propeller_rpm': prop.solve_propeller_rpm,
        'steady_state_optimizer.optimize_trim': trim.optimize_trim,
        'waypoint_guidance_v4.optimize_trim': trim.optimize_trim,
        'closed_loop_vessel_controller_v2.optimize_trim': trim.optimize_trim,
        'closed_loop_vessel_controller_v2.solve_propeller_rpm': prop.solve_propeller_rpm,
        'closed_loop_vessel_controller_v2.calculate_maximum_rpm': prop.calculate_maximum_rpm,
        'coupled_vessel_model.limited_propeller': limited.limited_propeller,
        __name__ + '.optimize_trim': trim.optimize_trim,
    }
    with ExitStack() as stack:
        for name, function in replacements.items():
            stack.enter_context(patch(name,function))
        rows=run(scenarios,methods)
    validate(rows)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--scenario',choices=['stationary_field','shifting_field','both'],default='both')
    p.add_argument('--method',choices=['A','B','C','all'],default='all')
    a=p.parse_args()
    optimized_run(('stationary_field','shifting_field') if a.scenario=='both' else (a.scenario,), ('A','B','C') if a.method=='all' else (a.method,))