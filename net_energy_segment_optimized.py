"""Experimental hybrid segment predictor, simulation only."""
import math
from dataclasses import replace
from transition_energy_model_optimized import predict_transition
from net_energy_segment import NetEnergySegmentEvaluator
from steady_state_optimizer_optimized import optimize_trim

class HybridSegmentEvaluator:
    def __init__(self, wind, samples=4, horizon=30.):
        if not math.isfinite(horizon) or horizon<=0:
            raise ValueError('Invalid horizon')
        self.wind=wind
        self.samples=samples
        self.horizon=horizon

    def evaluate_segment(self, vessel, start, end, speed, deadline):
        p=predict_transition(vessel,start,end,speed,self.wind,deadline,horizon=self.horizon)
        if p['status'] not in ('SUCCESS','HORIZON'):
            return None
        tail=None
        state=p['final_state']; arrival=p['arrival_time']; energy=p['final_energy_wh']
        if p['status']=='HORIZON':
            evaluator=NetEnergySegmentEvaluator(self.wind,battery_parameters=vessel.battery.parameters,samples=self.samples,trim=optimize_trim)
            tail=evaluator.evaluate_segment((state.x,state.y),end,speed,arrival,deadline,energy)
            if tail is None: return None
            arrival=tail['arrival_time']; energy=tail['final_energy_wh']
            state=replace(tail['samples'][-1]['trim']['state'],x=end[0],y=end[1])
        return dict(start=start,end=end,speed=speed,departure_time=vessel.time,
                    arrival_time=arrival,duration=arrival-vessel.time,
                    energy_wh=vessel.battery.energy_wh-energy,final_energy_wh=energy,
                    final_state=state,prefix=p,tail=tail,simulation_only=True)

def run_tests():
    from coupled_vessel_model_optimized import CoupledVessel
    from steady_state_optimizer_optimized import optimize_trim
    from waypoint_guidance_optimized import WaypointGuidance
    from time import perf_counter
    wind=lambda x,y,t:dict(wind_speed_mps=7.,wind_direction_deg=270.)
    trim=optimize_trim(0,.5,7,270,initial_soc=80)
    vessel=CoupledVessel(replace(trim['state'],x=0,y=0),initial_soc=80)
    g=WaypointGuidance(vessel,(0,0),(0,60),.5)
    while g.status=='RUNNING' and vessel.time<300: g.step(7,270)
    assert g.status=='SUCCESS'
    before=(vessel.state,vessel.time,vessel.battery.energy_wh)
    for name,turn,accel in [('D1',False,False),('D2',False,True),('D3',True,False),('D4',True,True)]:
        end=(60*math.sin(math.radians(53.13)),60+60*math.cos(math.radians(53.13))) if turn else (0,120)
        speed=1. if accel else .5
        old=NetEnergySegmentEvaluator(wind,samples=2).evaluate_segment((0,60),end,speed,vessel.time,600,vessel.battery.energy_wh)
        t=perf_counter(); full=predict_transition(vessel,(0,60),end,speed,wind,600,horizon=180); full_time=perf_counter()-t
        assert full['status']=='SUCCESS'
        for h in (15,30,45,60):
            t=perf_counter(); r=HybridSegmentEvaluator(wind,horizon=h).evaluate_segment(vessel,(0,60),end,speed,600); elapsed=perf_counter()-t
            assert r is not None and before==(vessel.state,vessel.time,vessel.battery.energy_wh)
            assert abs(r['energy_wh']-r['prefix']['energy_wh']-(r['tail']['energy_wh'] if r['tail'] else 0))<1e-8
            assert 0<=r['final_energy_wh']<=vessel.battery.parameters.capacity_wh
            print(f'{name} horizon={h}s old={old["energy_wh"]:.4f} hybrid={r["energy_wh"]:.4f} full={full["energy_wh"]:.4f} error={r["energy_wh"]-full["energy_wh"]:+.4f} Wh runtime={elapsed:.3f}s full_runtime={full_time:.3f}s',flush=True)
    assert HybridSegmentEvaluator(wind).evaluate_segment(vessel,(0,60),(0,120),.5,vessel.time+1) is None
    print('ALL HYBRID CONSISTENCY TESTS PASSED (accuracy requires review)')

if __name__=='__main__': run_tests()
