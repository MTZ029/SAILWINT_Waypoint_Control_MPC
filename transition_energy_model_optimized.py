"""Simulation-only nonlinear transition rollout; does not mutate live vessel."""
import math
from coupled_vessel_model_optimized import CoupledVessel
from waypoint_guidance_optimized import WaypointGuidance


def predict_transition(vessel, start, end, speed, wind, deadline, horizon=30., dt=.1):
    if not all(math.isfinite(x) for x in (*start,*end,speed,deadline,horizon,dt)) or speed<=0 or horizon<=0 or not 0<dt<=.1 or deadline<=vessel.time or start==end:
        raise ValueError('Invalid transition inputs')
    clone=CoupledVessel(vessel.state, initial_soc=vessel.battery.soc,
                        dynamics=vessel.dynamics, battery_parameters=vessel.battery.parameters)
    clone.time=vessel.time
    t0=clone.time; initial=clone.battery.energy_wh
    guidance=WaypointGuidance(clone,start,end,speed)
    stop=min(deadline,t0+horizon)
    distance=0.
    while guidance.status=='RUNNING' and clone.time<stop-1e-8:
        s=clone.state; t=clone.time
        w=wind(s.x,s.y,t)
        guidance.step(w['wind_speed_mps'],w['wind_direction_deg'],min(dt,stop-t))
        distance+=math.hypot(clone.state.x-s.x,clone.state.y-s.y)
        if clone.time==t: break
    status=guidance.status
    if status=='RUNNING': status='DEADLINE' if clone.time>=deadline-1e-8 else 'HORIZON'
    summary=clone.battery.get_summary()
    return dict(status=status,reason=guidance.reason,final_state=clone.state,
                arrival_time=clone.time,duration=clone.time-t0,
                energy_wh=initial-clone.battery.energy_wh,final_energy_wh=clone.battery.energy_wh,
                distance_m=distance,remaining_distance_m=math.dist((clone.state.x,clone.state.y),end),summary=summary)


def run_tests():
    from dataclasses import replace
    from steady_state_optimizer_optimized import optimize_trim
    from net_energy_segment import NetEnergySegmentEvaluator
    wind=lambda x,y,t:dict(wind_speed_mps=7.,wind_direction_deg=270.)
    trim=optimize_trim(0,.5,7,270,initial_soc=80)
    for name,turn,accelerate in [('D1',False,False),('D2',False,True),('D3',True,False),('D4',True,True)]:
        vessel=CoupledVessel(replace(trim['state'],x=0,y=0),initial_soc=80)
        g=WaypointGuidance(vessel,(0,0),(0,60),.5)
        while g.status=='RUNNING' and vessel.time<300: g.step(7,270)
        assert g.status=='SUCCESS'
        end=(60*math.sin(math.radians(53.13)),60+60*math.cos(math.radians(53.13))) if turn else (0,120)
        speed=1. if accelerate else .5
        before=(vessel.state,vessel.time,vessel.battery.energy_wh)
        short=predict_transition(vessel,(0,60),end,speed,wind,600,horizon=30)
        full=predict_transition(vessel,(0,60),end,speed,wind,600,horizon=180)
        assert before==(vessel.state,vessel.time,vessel.battery.energy_wh)
        assert short['status']=='HORIZON' and full['status']=='SUCCESS'
        assert abs(full['summary']['energy_balance_error_wh'])<1e-7
        g=WaypointGuidance(vessel,(0,60),end,speed)
        while g.status=='RUNNING' and vessel.time<600: g.step(7,270)
        actual=before[2]-vessel.battery.energy_wh
        assert g.status=='SUCCESS' and abs(actual-full['energy_wh'])<1e-7
        print(f'{name}: prefix={short["energy_wh"]:.6f} Wh, full={full["energy_wh"]:.6f} Wh, actual={actual:.6f} Wh, remaining after prefix={short["remaining_distance_m"]:.2f} m',flush=True)
    print('ALL TRANSITION ROLLOUT TESTS PASSED')

if __name__=='__main__': run_tests()
