"""Simulation-only segment audit; existing controllers are unchanged."""
import csv
import math
from pathlib import Path
from dataclasses import replace
from coupled_vessel_model import CoupledVessel
from steady_state_optimizer import optimize_trim
from net_energy_segment import NetEnergySegmentEvaluator
from net_energy_route_planner import NetEnergyRoutePlanner
from waypoint_guidance_v2 import WaypointGuidance
from net_energy_spatial_validation import TARGETS, DEADLINE


def wind(x,y,t):
    return dict(wind_speed_mps=5+3*math.exp(-((x+30)/35)**2),wind_direction_deg=270)


def run():
    initial=optimize_trim(0,1,wind(0,0,0)['wind_speed_mps'],270,initial_soc=80)['state']
    evaluator=NetEnergySegmentEvaluator(wind,samples=2)
    planner=NetEnergyRoutePlanner(evaluator,speeds=(.5,1,2),detour_fraction=.25)
    plan=planner.solve((0,0),TARGETS,0,800,DEADLINE-10)
    if not plan: raise RuntimeError('No optimized plan')
    direct=[dict(start=a,end=b,speed=1.,mandatory_arrival=True) for a,b in zip(((0,0),)+TARGETS,TARGETS)]
    rows=[]
    for method,segments in [('A',direct),('B',plan['segments'])]:
        vessel=CoupledVessel(replace(initial,x=0,y=0),initial_soc=80)
        for i,seg in enumerate(segments,1):
            before=vessel.battery.get_summary(); t0=vessel.time
            s=vessel.state; pos=(s.x,s.y)
            pred=evaluator.evaluate_segment(seg['start'],seg['end'],seg['speed'],t0,DEADLINE,vessel.battery.energy_wh)
            g=WaypointGuidance(vessel,seg['start'],seg['end'],seg['speed'])
            distance=0.; turn=0.; peak=0.
            while g.status=='RUNNING' and vessel.time<DEADLINE-1e-8:
                old=vessel.state; w=wind(old.x,old.y,vessel.time)
                g.step(w['wind_speed_mps'],w['wind_direction_deg'],min(.1,DEADLINE-vessel.time))
                s=vessel.state
                distance+=math.hypot(s.x-old.x,s.y-old.y)
                turn+=abs((s.heading-old.heading+180)%360-180)
                peak=max(peak,abs(s.r))
            after=vessel.battery.get_summary()
            actual=before['remaining_energy_wh']-after['remaining_energy_wh']
            def delta(key): return after[key]-before[key]
            row=dict(method=method,segment=i,start=seg['start'],actual_start=pos,end=seg['end'],speed=seg['speed'],mandatory=seg['mandatory_arrival'],status=g.status if g.status!='RUNNING' else 'DEADLINE',reason=g.reason,planned_net_wh=seg.get('energy_wh'),predicted_net_wh=pred['energy_wh'] if pred else None,actual_net_wh=actual,net_error_wh=actual-pred['energy_wh'] if pred else None,predicted_motor_wh=pred['summary']['motor_energy_wh'] if pred else None,actual_motor_wh=delta('motor_energy_wh'),predicted_generation_wh=pred['summary']['generated_energy_wh'] if pred else None,actual_generation_wh=delta('generated_energy_wh'),actual_aux_wh=delta('auxiliary_energy_wh'),actual_losses_wh=delta('battery_losses_wh'),predicted_time_s=pred['duration'] if pred else None,actual_time_s=vessel.time-t0,planned_distance_m=math.dist(seg['start'],seg['end']),actual_distance_m=distance,heading_travel_deg=turn,peak_yaw_rate_rad_s=peak,arrival_error_m=math.dist((vessel.state.x,vessel.state.y),seg['end']))
            assert abs(after['energy_balance_error_wh'])<1e-7
            rows.append(row); print(row,flush=True)
            if g.status!='SUCCESS': break
        print(method,'total net Wh',800-vessel.battery.energy_wh,flush=True)
    out=Path('data/net_energy_diagnosis'); out.mkdir(parents=True,exist_ok=True)
    with (out/'segments.csv').open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    print(out/'segments.csv')

if __name__=='__main__': run()
