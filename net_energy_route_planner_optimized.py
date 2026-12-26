"""Experimental state-propagating beam search. Simulation only."""
import math
from time import perf_counter
from coupled_vessel_model_optimized import CoupledVessel
from net_energy_segment_optimized import HybridSegmentEvaluator

class TransitionAwareRoutePlanner:
    def __init__(self, evaluator, speeds=(.5,1.,2.), beam_width=3, detour_fraction=.25):
        self.evaluator=evaluator
        self.speeds=tuple(sorted(set(speeds)))
        if not self.speeds or any(not math.isfinite(s) or s<=0 for s in self.speeds):
            raise ValueError('Invalid speeds')
        if not isinstance(beam_width,int) or beam_width<1 or not 0<=detour_fraction<=1:
            raise ValueError('Invalid search settings')
        self.beam_width=beam_width; self.detour_fraction=detour_fraction

    def solve(self,vessel,targets,deadline):
        targets=tuple(tuple(p) for p in targets)
        if any(len(p)!=2 or not all(map(math.isfinite,p)) for p in targets) or not math.isfinite(deadline) or deadline<=vessel.time:
            raise ValueError('Invalid mission')
        t0=perf_counter(); initial=vessel.battery.energy_wh
        params=vessel.battery.parameters
        labels=[dict(segments=[],final_state=vessel.state,arrival_time=vessel.time,final_energy_wh=initial)]
        evaluated=0
        def retain(items):
            energy=sorted(items,key=lambda a:(-a['final_energy_wh'],a['arrival_time']))
            time=sorted(items,key=lambda a:(a['arrival_time'],-a['final_energy_wh']))
            out=[]
            for pair in zip(energy,time):
                for item in pair:
                    if not any(item is old for old in out): out.append(item)
                    if len(out)>=self.beam_width: return out
            return out
        for index,target in enumerate(targets):
            candidates=[]
            for label in labels:
                s=label['final_state']; pos=(s.x,s.y)
                if math.dist(pos,target)<=2:
                    candidates.append(label); continue
                dx,dy=target[0]-pos[0],target[1]-pos[1]
                paths=[(target,)]
                if self.detour_fraction:
                    for f in (-self.detour_fraction,self.detour_fraction):
                        paths.append(((pos[0]+dx/2-f*dy,pos[1]+dy/2+f*dx),target))
                for path in paths:
                    partial=[label]
                    for j,end in enumerate(path):
                        nxt=[]
                        for prev in partial:
                            s=prev['final_state']; start=(s.x,s.y)
                            if math.dist(start,end)<=2:
                                nxt.append(prev); continue
                            if prev['arrival_time']>=deadline: continue
                            clone=CoupledVessel(s,initial_soc=100*prev['final_energy_wh']/params.capacity_wh,dynamics=vessel.dynamics,battery_parameters=params)
                            clone.time=prev['arrival_time']
                            for speed in self.speeds:
                                evaluated+=1
                                seg=self.evaluator.evaluate_segment(clone,start,end,speed,deadline)
                                if seg is None: continue
                                seg=dict(seg,initial_state=s,initial_energy_wh=prev['final_energy_wh'],mandatory_waypoint_index=index,mandatory_arrival=j==len(path)-1)
                                nxt.append(dict(segments=prev['segments']+[seg],final_state=seg['final_state'],arrival_time=seg['arrival_time'],final_energy_wh=seg['final_energy_wh']))
                        partial=retain(nxt)
                    candidates.extend(partial)
            if not candidates: return None
            labels=retain(candidates)
        best=max(labels,key=lambda a:(a['final_energy_wh'],-a['arrival_time']))
        return dict(best,energy_wh=initial-best['final_energy_wh'],evaluated_segments=evaluated,solve_seconds=perf_counter()-t0,simulation_only=True)

def run_tests():
    from steady_state_optimizer_optimized import optimize_trim
    from dataclasses import replace
    wind=lambda x,y,t:dict(wind_speed_mps=7.,wind_direction_deg=270.)
    trim=optimize_trim(0,.5,7,270,initial_soc=80)
    vessel=CoupledVessel(replace(trim['state'],x=0,y=0),initial_soc=80)
    before=(vessel.state,vessel.time,vessel.battery.energy_wh)
    targets=((0,60),(48,96))
    p=TransitionAwareRoutePlanner(HybridSegmentEvaluator(wind,samples=2),speeds=(.5,1.),beam_width=2,detour_fraction=0)
    r=p.solve(vessel,targets,300)
    assert r and len(r['segments'])==2
    a,b=r['segments']
    assert a['final_state']==b['initial_state']
    assert a['arrival_time']==b['departure_time']
    assert abs(a['final_energy_wh']-b['initial_energy_wh'])<1e-8
    assert abs(sum(s['energy_wh'] for s in r['segments'])-r['energy_wh'])<1e-8
    assert [s['end'] for s in r['segments']]==list(targets)
    assert before==(vessel.state,vessel.time,vessel.battery.energy_wh)
    assert r['arrival_time']<=300
    print('State, time, energy and ordered waypoint continuity: PASSED',flush=True)
    print('Selected speeds:',[s['speed'] for s in r['segments']], 'energy Wh:',r['energy_wh'],'arrival s:',r['arrival_time'],'solve s:',r['solve_seconds'],flush=True)
    assert p.solve(vessel,targets,1) is None
    print('Deadline rejection: PASSED',flush=True)
    p=TransitionAwareRoutePlanner(HybridSegmentEvaluator(wind,samples=2),speeds=(1.,),beam_width=2,detour_fraction=.25)
    r=p.solve(vessel,((0,60),),300)
    assert r and r['segments'][-1]['end']==(0,60) and r['evaluated_segments']>=3
    assert before==(vessel.state,vessel.time,vessel.battery.energy_wh)
    print('Detour search: PASSED',r['evaluated_segments'],'evaluations',r['solve_seconds'],'s',flush=True)
    print('ALL TRANSITION-AWARE ROUTE PLANNER TESTS PASSED')

if __name__=='__main__': run_tests()
