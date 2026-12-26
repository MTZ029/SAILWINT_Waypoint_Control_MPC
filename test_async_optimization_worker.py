import os
import time
import math
from dataclasses import replace
from multiprocessing import freeze_support
from async_optimization_worker import OptimizationWorker, WindSnapshot, snapshot, solve_request

def wait(worker,timeout=120):
    start=time.perf_counter(); ticks=0; longest=0.
    while time.perf_counter()-start<timeout:
        t=time.perf_counter(); result=worker.poll(); longest=max(longest,time.perf_counter()-t)
        if result is not None: return result,ticks,longest
        ticks+=1; time.sleep(.02)
    raise AssertionError('Planning timeout (shutdown may wait for running solve)')

def main():
    from coupled_vessel_model_advanced import CoupledVessel
    from steady_state_optimizer_advanced import optimize_trim
    trim=optimize_trim(0,1,7,270)
    assert trim is not None
    v=CoupledVessel(replace(trim['state'],x=0,y=0),initial_soc=80)
    req=snapshot(1,v,((0,60),(20,120)),300,WindSnapshot(),speeds=(.5,1.),beam_width=2,detour_fraction=0.)
    reference=solve_request(req)
    assert reference['status']=='FEASIBLE'
    with OptimizationWorker() as worker:
        worker.submit(req)
        try: worker.submit(req)
        except RuntimeError: pass
        else: raise AssertionError('Overlapping request accepted')
        # Change the parent vessel after submission; request must stay unchanged.
        v.state=replace(v.state,x=5); v.time=1.
        result,ticks,poll=wait(worker)
        assert result['status']=='FEASIBLE',result
        assert result['pid']!=os.getpid() and result['request_id']==1
        assert result['snapshot_time']==0 and v.state.x==5 and v.time==1
        a,b=reference['plan'],result['plan']
        assert abs(a['energy_wh']-b['energy_wh'])<1e-6
        assert abs(a['arrival_time']-b['arrival_time'])<1e-5
        assert [(s['start'],s['end'],s['speed']) for s in a['segments']]==[(s['start'],s['end'],s['speed']) for s in b['segments']]
        print('Independent process, snapshot isolation, route regression: PASSED')
        print('Worker PID:',result['pid'],'parent PID:',os.getpid(),'poll cycles:',ticks,'max poll seconds:',poll,'latency:',result['latency_seconds'])
        worker.submit(replace(req,request_id=2,deadline=1.))
        r,_,_=wait(worker); assert r['status']=='INFEASIBLE',r
        print('Infeasible request: PASSED')
        worker.submit(replace(req,request_id=3,speeds=(-1.,)))
        r,_,_=wait(worker); assert r['status']=='ERROR',r
        print('Exception propagation: PASSED')
        worker.submit(replace(req,request_id=4))
        r,_,_=wait(worker); assert r['status']=='FEASIBLE' and r['request_id']==4
        print('Worker recovery: PASSED')
    print('ALL ASYNCHRONOUS WORKER TESTS PASSED')

if __name__=='__main__':
    freeze_support(); main()
