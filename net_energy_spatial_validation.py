"""Simulation-only comparison of fixed speed, fixed optimal plan and MPC."""
import csv
import math
from pathlib import Path
from time import perf_counter
from dataclasses import replace
from coupled_vessel_model import CoupledVessel
from steady_state_optimizer import optimize_trim
from net_energy_segment import NetEnergySegmentEvaluator
from net_energy_route_planner import NetEnergyRoutePlanner
from net_energy_mission_executor import execute
from net_energy_mpc_controller import execute_mpc

TARGETS=((0,120),(40,240))
DEADLINE=600.

def run():
    rows=[]
    initial=optimize_trim(0,1,5+3*math.exp(-(30/35)**2),270,initial_soc=80)['state']
    for scenario in ('stationary_field','shifting_field'):
        def actual(x,y,t):
            center = 30 if scenario=='shifting_field' and t>=150 else -30
            speed = 5 + 3*math.exp(-((x-center)/35)**2)
            return dict(wind_speed_mps=speed,wind_direction_deg=270)
        def forecast(x,y,t): return actual(x,y,0)
        for method in ('A','B','C'):
            vessel=CoupledVessel(replace(initial,x=0,y=0),initial_soc=80)
            start=perf_counter()
            provider=(lambda x,y,t: actual(x,y,vessel.time)) if method=='C' else forecast
            planner=NetEnergyRoutePlanner(NetEnergySegmentEvaluator(provider,samples=2),speeds=(.5,1,2),detour_fraction=.25)
            if method=='C':
                result=execute_mpc(planner,vessel,TARGETS,actual,DEADLINE,interval=30,reserve=10)
                times=[s['solve_seconds'] for s in result['solves']]
            else:
                tick=perf_counter()
                if method=='A':
                    plan=dict(energy_wh=None,segments=[dict(start=a,end=b,speed=1.,mandatory_arrival=True) for a,b in zip(((0,0),)+TARGETS,TARGETS)])
                    times=[]
                else:
                    plan=planner.solve((0,0),TARGETS,0,800,DEADLINE-10)
                    times=[perf_counter()-tick]
                result=execute(plan,vessel,actual,DEADLINE) if plan else dict(status='FAILED',reason='No initial plan',arrivals=[],time_s=0,actual_energy_wh=0,battery=vessel.battery.get_summary())
            b=result['battery']; arrivals=[a for a in result['arrivals'] if a.get('mandatory',True)]
            assert abs(b['energy_balance_error_wh'])<1e-7
            assert 0<=b['soc_percent']<=100
            assert result['time_s']<=DEADLINE+1e-7
            assert math.isclose(result['actual_energy_wh'],800-b['remaining_energy_wh'],abs_tol=1e-7)
            if result['status']=='SUCCESS':
                assert tuple(a['target'] for a in arrivals)==TARGETS
                assert all(a['error_m']<=2 for a in arrivals)
            row=dict(scenario=scenario,method=method,status=result['status'],reason=result['reason'],time_s=result['time_s'],net_wh=result['actual_energy_wh'],soc_percent=b['soc_percent'],generated_wh=b['generated_energy_wh'],motor_wh=b['motor_energy_wh'],aux_wh=b['auxiliary_energy_wh'],losses_wh=b['battery_losses_wh'],arrivals=len(arrivals),max_arrival_error_m=max((a['error_m'] for a in arrivals),default=None),solves=len(times),max_solve_s=max(times,default=0),total_solve_s=sum(times),wall_s=perf_counter()-start)
            rows.append(row)
            print(row,flush=True)
    out=Path('data/net_energy_spatial_validation'); out.mkdir(parents=True,exist_ok=True)
    with (out/'comparison.csv').open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    print('Consistency checks passed. Mission failures, if any, are reported above.')
    print(out/'comparison.csv')

if __name__=='__main__': run()
