from copy import deepcopy
from dataclasses import replace
from async_optimization_worker import WindSnapshot, solve_request
from future_state_predictor import predicted_request
from test_future_state_predictor import make_active
from safe_route_switching import prepare, activate, signature, Policy


def main():
    wind=WindSnapshot(); active=make_active(wind)
    predicted,req=predicted_request(1,active,wind,5,300,speeds=(1.,),detour_fraction=0.)
    result=solve_request(req); assert result['status']=='FEASIBLE',result
    def check(a,r=result,version=1,policy=Policy()):
        before=signature(a); d=prepare(a,predicted,req,r,wind,version,1,policy); assert signature(a)==before; return d
    assert check(active)['status']=='DEFER'
    a=deepcopy(predicted); assert check(a,dict(result,request_id=99))['status']=='REJECT'
    assert check(a,version=2)['status']=='REJECT'
    assert check(a,dict(result,status='INFEASIBLE'))['status']=='REJECT'
    b=deepcopy(a); b.vessel.time+=3; assert check(b)['status']=='REJECT'
    b=deepcopy(a); b.vessel.state=replace(b.vessel.state,x=b.vessel.state.x+10); assert check(b)['status']=='REJECT'
    b=deepcopy(a); b.vessel.state=replace(b.vessel.state,heading=b.vessel.state.heading+40); assert check(b)['status']=='REJECT'
    b=deepcopy(a); b.arrivals.append((0,15)); assert check(b)['status']=='REJECT'
    assert check(a,policy=Policy(minimum_energy_wh=900))['status']=='REJECT'
    bad=deepcopy(result); bad['plan']['arrival_time']=301; assert check(a,bad)['status']=='REJECT'
    bad=deepcopy(result); bad['plan']['segments'][-1]['mandatory_arrival']=False; assert check(a,bad)['status']=='REJECT'
    print('Identity, timing, state, battery and waypoint rejection: PASSED')
    d=check(a); assert d['status']=='ACCEPT',d
    b=deepcopy(a); b.vessel.time+=.1; assert not activate(b,d,1,1)
    vessel=a.vessel; battery=vessel.battery; g=a.guidance; integral=g.controller.integral; heading=g.heading_reference; slip=g.filtered_slip
    assert activate(a,d,1,1); assert a.vessel is vessel and a.vessel.battery is battery
    assert a.guidance.controller.integral==integral and a.guidance.heading_reference==heading and a.guidance.filtered_slip==slip
    assert a.guidance.controller.vessel is vessel
    while a.status=='RUNNING' and a.vessel.time<300: a.step(wind)
    assert a.status=='SUCCESS' and tuple(a.arrivals)==req.targets
    assert abs(a.vessel.time-d['arrival_time'])<1e-7
    assert abs(a.vessel.battery.energy_wh-d['final_energy_wh'])<1e-7
    print('Full rollout, atomic activation and controller memory: PASSED')
    print('ALL SAFE ROUTE SWITCHING TESTS PASSED')

if __name__=='__main__': main()
