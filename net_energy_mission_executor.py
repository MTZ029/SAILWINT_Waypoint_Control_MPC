"""Simulation-only fixed predictive route execution, without replanning."""
import math
from dataclasses import replace
from coupled_vessel_model import CoupledVessel
from waypoint_guidance_v2 import WaypointGuidance
from net_energy_segment import NetEnergySegmentEvaluator
from net_energy_route_planner import NetEnergyRoutePlanner

def execute(plan,vessel,wind,deadline,dt=.1):
    if not plan or not 0<dt<=.1 or not math.isfinite(deadline): raise ValueError('Invalid execution settings')
    initial=vessel.battery.energy_wh
    arrivals=[]
    def result(status,reason=''):
        return dict(status=status,reason=reason,arrivals=arrivals,time_s=vessel.time,predicted_energy_wh=plan['energy_wh'],actual_energy_wh=initial-vessel.battery.energy_wh,battery=vessel.battery.get_summary())
    for seg in plan['segments']:
        g=WaypointGuidance(vessel,seg['start'],seg['end'],seg['speed'])
        while g.status=='RUNNING':
            if vessel.time>=deadline-1e-8: return result('FAILED','Deadline reached')
            s=vessel.state; w=wind(s.x,s.y,vessel.time)
            g.step(w['wind_speed_mps'],w['wind_direction_deg'],min(dt,deadline-vessel.time))
        if g.status!='SUCCESS': return result('FAILED',g.reason)
        s=vessel.state
        arrivals.append(dict(target=seg['end'],mandatory=seg['mandatory_arrival'],error_m=math.dist((s.x,s.y),seg['end']),time_s=vessel.time,energy_wh=vessel.battery.energy_wh))
    return result('SUCCESS')

def run_tests():
    for name,ws,wd in [('Calm',0,0),('Crosswind',8,270)]:
        def wind(x,y,t): return dict(wind_speed_mps=ws,wind_direction_deg=wd)
        planner=NetEnergyRoutePlanner(NetEnergySegmentEvaluator(wind,samples=2),speeds=(1,),detour_fraction=0)
        targets=((0,60),(20,120))
        plan=planner.solve((0,0),targets,0,800,300)
        assert plan is not None
        def make_vessel(): return CoupledVessel(replace(plan['segments'][0]['samples'][0]['trim']['state'],x=0,y=0))
        r=execute(plan,make_vessel(),wind,300)
        print(name,r['status'],r['reason'],'time',round(r['time_s'],2),'predicted Wh',round(r['predicted_energy_wh'],3),'actual Wh',round(r['actual_energy_wh'],3),flush=True)
        assert r['status']=='SUCCESS',r['reason']
        assert tuple(a['target'] for a in r['arrivals'] if a['mandatory'])==targets
        assert all(a['error_m']<=2 for a in r['arrivals'])
        assert abs(r['battery']['energy_balance_error_wh'])<1e-7
        assert 0<=r['battery']['soc_percent']<=100
        assert execute(plan,make_vessel(),wind,.1)['status']=='FAILED'
        print(name+' route, energy balance and deadline: PASSED',flush=True)
    print('ALL NET ENERGY MISSION EXECUTION TESTS PASSED')

if __name__=='__main__': run_tests()
