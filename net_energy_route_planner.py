"""Bounded beam search for simulation-only net-energy route prediction."""
import math
from net_energy_segment import NetEnergySegmentEvaluator

class NetEnergyRoutePlanner:
    def __init__(self, evaluator, speeds=(0.5,1.0,2.0), beam_width=6, detour_fraction=0.25):
        self.evaluator=evaluator
        self.speeds=tuple(sorted(set(speeds)))
        if not self.speeds or any(not math.isfinite(s) or s<=0 for s in self.speeds):
            raise ValueError('Invalid speeds')
        if not isinstance(beam_width,int) or beam_width<1 or not 0<=detour_fraction<=1:
            raise ValueError('Invalid search settings')
        self.beam_width=beam_width
        self.detour_fraction=detour_fraction

    def solve(self, position, targets, current_time, remaining_energy, deadline):
        position=tuple(position); targets=tuple(tuple(p) for p in targets)
        if any(len(p)!=2 or not all(map(math.isfinite,p)) for p in (position,)+targets):
            raise ValueError('Invalid coordinates')
        if not all(map(math.isfinite,(current_time,remaining_energy,deadline))) or not 0<=current_time<=deadline or not 0<=remaining_energy<=self.evaluator.parameters.capacity_wh:
            raise ValueError('Invalid mission state')
        labels=[dict(segments=[],arrival_time=current_time,final_energy_wh=remaining_energy)]
        evaluated=0
        for index,target in enumerate(targets):
            dx,dy=target[0]-position[0],target[1]-position[1]
            distance=math.hypot(dx,dy)
            if distance==0: continue
            future=sum(math.dist(a,b) for a,b in zip(targets[index:],targets[index+1:]))
            limit=deadline-future/max(self.speeds)
            paths=[(target,)]
            if self.detour_fraction:
                for sign in (-1,1):
                    f=sign*self.detour_fraction
                    paths.append(((position[0]+dx/2-f*dy,position[1]+dy/2+f*dx),target))
            candidates=[]
            for label in labels:
                for path in paths:
                    partial=[label]; start=position
                    for j,end in enumerate(path):
                        next_partial=[]
                        tail=sum(math.dist(a,b) for a,b in zip(path[j:],path[j+1:]))
                        for prev in partial:
                            for speed in self.speeds:
                                if prev['arrival_time']+math.dist(start,end)/speed+tail/max(self.speeds)>limit+1e-9: continue
                                evaluated+=1
                                seg=self.evaluator.evaluate_segment(start,end,speed,prev['arrival_time'],limit-tail/max(self.speeds),prev['final_energy_wh'])
                                if seg is None: continue
                                seg=dict(seg,mandatory_waypoint_index=index,mandatory_arrival=j==len(path)-1)
                                next_partial.append(dict(segments=prev['segments']+[seg],arrival_time=seg['arrival_time'],final_energy_wh=seg['final_energy_wh']))
                        partial=next_partial; start=end
                    candidates.extend(partial)
            if not candidates: return None
            # Retain high-energy and early-arrival alternatives. No positive-cost pruning.
            energy_order=sorted(candidates,key=lambda a:(-a['final_energy_wh'],a['arrival_time']))
            time_order=sorted(candidates,key=lambda a:(a['arrival_time'],-a['final_energy_wh']))
            labels=[]
            for a,b in zip(energy_order,time_order):
                for item in (a,b):
                    if not any(item is old for old in labels): labels.append(item)
                    if len(labels)>=self.beam_width: break
                if len(labels)>=self.beam_width: break
            position=target
        best=max(labels,key=lambda a:(a['final_energy_wh'],-a['arrival_time']))
        return dict(best,energy_wh=remaining_energy-best['final_energy_wh'],evaluated_segments=evaluated,simulation_only=True)


def run_tests():
    def wind(x,y,t): return dict(wind_speed_mps=8 if x>=50 else 0,wind_direction_deg=270)
    def trim(course,speed,ws,wd,**kw): return dict(motor_w=100,wind_w=300 if ws else 0)
    e=NetEnergySegmentEvaluator(wind,samples=2,trim=trim)
    p=NetEnergyRoutePlanner(e,speeds=(1,2),detour_fraction=.25)
    r=p.solve((0,0),((50,0),(100,0)),0,800,200)
    assert r and r['final_energy_wh']>800
    assert [s['end'] for s in r['segments'] if s['mandatory_arrival']]==[(50,0),(100,0)]
    for a,b in zip(r['segments'],r['segments'][1:]):
        assert a['end']==b['start'] and a['arrival_time']==b['departure_time']
        assert math.isclose(a['final_energy_wh']-b['energy_wh'],b['final_energy_wh'])
    print('Ordered waypoints, charging and continuity: PASSED')
    assert p.solve((0,0),((100,0),),0,800,10) is None
    assert p.solve((0,0),((50,0),),0,0,200) is None
    print('Deadline and insufficient battery: PASSED')
    r=p.solve((50,0),((100,0),),0,1000,200)
    assert r['final_energy_wh']<=1000
    print('Capacity protection: PASSED')
    # Real model smoke test, deliberately small search.
    e=NetEnergySegmentEvaluator(lambda x,y,t:dict(wind_speed_mps=8,wind_direction_deg=270),samples=2)
    p=NetEnergyRoutePlanner(e,speeds=(1,),detour_fraction=0)
    r=p.solve((0,0),((0,60),(60,120)),0,800,300)
    assert r and len(r['segments'])==2 and r['energy_wh']<0
    print('Real trim route: PASSED',r['energy_wh'],'Wh',r['arrival_time'],'s')
    print('ALL NET ENERGY ROUTE PLANNER TESTS PASSED')

if __name__=='__main__': run_tests()
