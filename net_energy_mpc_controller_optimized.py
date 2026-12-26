"""Simulation-only shrinking-horizon route MPC; synchronous planning."""
import math
from dataclasses import replace
from time import perf_counter
from coupled_vessel_model_optimized import CoupledVessel
from waypoint_guidance_optimized import WaypointGuidance
from net_energy_segment_optimized import HybridSegmentEvaluator
from net_energy_route_planner_optimized import TransitionAwareRoutePlanner


def execute_mpc(planner, vessel, targets, wind, deadline, interval=30., reserve=10., dt=.1):
    targets=tuple(tuple(p) for p in targets)
    if not all(math.isfinite(x) for x in (deadline,interval,reserve,dt)) or interval<=0 or reserve<0 or not 0<dt<=.1 or deadline<=vessel.time:
        raise ValueError('Invalid MPC settings')
    initial=vessel.battery.energy_wh
    arrivals=[]; solves=[]; index=0; segments=[]; guidance=None; next_plan=vessel.time
    def result(status,reason=''):
        return dict(status=status,reason=reason,arrivals=arrivals,solves=solves,time_s=vessel.time,actual_energy_wh=initial-vessel.battery.energy_wh,battery=vessel.battery.get_summary())
    while index<len(targets):
        s=vessel.state; pos=(s.x,s.y)
        if math.dist(pos,targets[index])<=2:
            arrivals.append(dict(target=targets[index],error_m=math.dist(pos,targets[index]),time_s=vessel.time,energy_wh=vessel.battery.energy_wh))
            index+=1; segments=[]; guidance=None; next_plan=vessel.time
            continue
        if vessel.time>=deadline-1e-8: return result('FAILED','Deadline reached')
        if vessel.time>=next_plan-1e-8 or not segments:
            start=perf_counter(); limit=max(vessel.time,deadline-reserve)
            plan=planner.solve(vessel,targets[index:],limit) if limit>vessel.time else None
            if plan is None and limit<deadline:
                plan=planner.solve(vessel,targets[index:],deadline)
            solves.append(dict(time_s=vessel.time,position=pos,remaining_energy_wh=vessel.battery.energy_wh,waypoint_index=index,solve_seconds=perf_counter()-start,feasible=bool(plan),predicted_energy_wh=plan['energy_wh'] if plan else None))
            if not plan or not plan['segments']: return result('FAILED','No feasible remaining plan')
            segments=list(plan['segments']); guidance=None; next_plan=vessel.time+interval
        if guidance is None:
            seg=segments[0]; guidance=WaypointGuidance(vessel,seg['start'],seg['end'],seg['speed'])
        w=wind(s.x,s.y,vessel.time)
        status=guidance.step(w['wind_speed_mps'],w['wind_direction_deg'],min(dt,deadline-vessel.time))
        if status=='FAILED': return result('FAILED',guidance.reason)
        if status=='SUCCESS':
            if segments[0]['mandatory_arrival']:
                # Record mandatory arrival on next iteration, using actual position.
                if math.dist((vessel.state.x,vessel.state.y),targets[index])>2: return result('FAILED','Mandatory arrival mismatch')
            segments.pop(0); guidance=None
    return result('SUCCESS')


def run_tests():
    from steady_state_optimizer_optimized import optimize_trim
    targets=((0,60),(20,120))
    for name,ws in [('Calm',0),('Crosswind',8)]:
        def wind(x,y,t): return dict(wind_speed_mps=ws,wind_direction_deg=270)
        planner=TransitionAwareRoutePlanner(HybridSegmentEvaluator(wind,samples=2),speeds=(1,),detour_fraction=0)
        trim=optimize_trim(0,1,ws,270,initial_soc=80)
        vessel=CoupledVessel(replace(trim['state'],x=0,y=0),initial_soc=80)
        r=execute_mpc(planner,vessel,targets,wind,300)
        print(name,r['status'],r['reason'],'time',round(r['time_s'],1),'Wh',round(r['actual_energy_wh'],3),'solves',len(r['solves']),'max solve s',round(max(a['solve_seconds'] for a in r['solves']),3),flush=True)
        assert r['status']=='SUCCESS',r['reason']
        assert tuple(a['target'] for a in r['arrivals'])==targets
        assert all(a['error_m']<=2 for a in r['arrivals'])
        assert len(r['solves'])>=3
        assert abs(r['battery']['energy_balance_error_wh'])<1e-7
        assert all(b['time_s']>a['time_s'] for a,b in zip(r['solves'],r['solves'][1:]))
    print('ALL CORRECTED MPC TESTS PASSED')

if __name__=='__main__': run_tests()
