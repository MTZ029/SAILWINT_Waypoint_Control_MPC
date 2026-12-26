"""Simulation-only 2x2 transition experiment, no controller modifications."""
import csv
import math
from pathlib import Path
from dataclasses import replace
from coupled_vessel_model import CoupledVessel
from steady_state_optimizer import optimize_trim
from waypoint_guidance_v2 import WaypointGuidance
from net_energy_segment import NetEnergySegmentEvaluator

class LoggedVessel(CoupledVessel):
    def step(self,*args,**kwargs):
        self.last = super().step(*args,**kwargs)
        return self.last

def wind(x,y,t):
    return dict(wind_speed_mps=7.,wind_direction_deg=270.)

def run():
    out=Path('data/net_energy_transition_validation'); out.mkdir(parents=True,exist_ok=True)
    initial=optimize_trim(0,.5,7,270,initial_soc=80)
    if initial is None: raise RuntimeError('No initial trim')
    evaluator=NetEnergySegmentEvaluator(wind,samples=2)
    rows=[]; history=[]
    for name,turn,accelerate in [('D1',False,False),('D2',False,True),('D3',True,False),('D4',True,True)]:
        vessel=LoggedVessel(replace(initial['state'],x=0,y=0),initial_soc=80)
        points=((0,0),(0,60),(60*math.sin(math.radians(53.13)),60+60*math.cos(math.radians(53.13))) if turn else (0,120))
        for i,(a,b) in enumerate(zip(points,points[1:]),1):
            speed=1. if accelerate and i==2 else .5
            t0=vessel.time; before=vessel.battery.get_summary(); rotation=0.; distance=0.
            pred=evaluator.evaluate_segment(a,b,speed,t0,600,vessel.battery.energy_wh)
            g=WaypointGuidance(vessel,a,b,speed)
            while g.status=='RUNNING' and vessel.time<600-1e-8:
                old=vessel.state; t=vessel.time
                g.step(7,270,min(.1,600-t)); s=vessel.state
                if vessel.time==t: break
                z=vessel.last; c=g.controller; e=z['energy']
                rotation+=abs((s.heading-old.heading+180)%360-180); distance+=math.hypot(s.x-old.x,s.y-old.y)
                history.append(dict(case=name,segment=i,time_s=vessel.time,segment_time_s=vessel.time-t0,x_m=s.x,y_m=s.y,heading_deg=s.heading,reference_heading_deg=c.trim['state'].heading,surge_mps=s.u,reference_surge_mps=c.trim['state'].u,sway_mps=s.v,yaw_rate_rad_s=s.r,sideslip_deg=math.degrees(math.atan2(s.v,s.u)),port_w=z['port']['electrical_power_w'],starboard_w=z['starboard']['electrical_power_w'],wind_w=e['wind_power_w'],rotor_1_reference_deg=c.trim['rotor_angle_1'],rotor_2_reference_deg=c.trim['rotor_angle_2'],battery_wh=vessel.battery.energy_wh))
            after=vessel.battery.get_summary(); actual=before['remaining_energy_wh']-after['remaining_energy_wh']
            row=dict(case=name,segment=i,status=g.status if g.status!='RUNNING' else 'DEADLINE',reason=g.reason,speed_mps=speed,predicted_net_wh=pred['energy_wh'] if pred else None,actual_net_wh=actual,net_error_wh=actual-pred['energy_wh'] if pred else None,predicted_motor_wh=pred['summary']['motor_energy_wh'] if pred else None,actual_motor_wh=after['motor_energy_wh']-before['motor_energy_wh'],actual_generation_wh=after['generated_energy_wh']-before['generated_energy_wh'],duration_s=vessel.time-t0,heading_travel_deg=rotation,distance_m=distance,arrival_error_m=math.dist((vessel.state.x,vessel.state.y),b))
            assert abs(after['energy_balance_error_wh'])<1e-7
            if g.status=='SUCCESS': assert row['arrival_error_m']<=2
            rows.append(row); print(row,flush=True)
            if g.status!='SUCCESS': break
    for filename,data in [('segments.csv',rows),('telemetry.csv',history)]:
        if data:
            with (out/filename).open('w',newline='',encoding='utf-8') as f:
                writer=csv.DictWriter(f,fieldnames=list(data[0])); writer.writeheader(); writer.writerows(data)
    print('Consistency checks passed; inspect individual mission status.',out,flush=True)

if __name__=='__main__': run()
