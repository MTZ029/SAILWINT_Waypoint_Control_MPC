from copy import deepcopy
from dataclasses import replace
from multiprocessing import freeze_support
from time import perf_counter, sleep
import os
from async_planning_pipeline import PlanningPipeline, make_request, run_pipeline
from async_optimization_worker import WindSnapshot
from safe_route_switching import signature, activate
from test_future_state_predictor import make_active

def wait(worker):
    start=perf_counter(); ticks=0; longest=0.
    while perf_counter()-start<180:
        t=perf_counter(); r=worker.poll(); longest=max(longest,perf_counter()-t)
        if r is not None: return r,ticks,longest
        ticks+=1; sleep(.02)
    raise AssertionError('Pipeline timeout; shutdown may wait')

def main():
    wind=WindSnapshot(); active=make_active(wind); before=signature(active)
    job=make_request(1,1,active,wind,5,300,speeds=(1.,),detour_fraction=0.)
    reference=run_pipeline(job); assert reference['status']=='READY',reference
    assert signature(active)==before
    with PlanningPipeline() as worker:
        worker.submit(job)
        try: worker.submit(job)
        except RuntimeError: pass
        else: raise AssertionError('Overlapping job accepted')
        active.step(wind)
        r,ticks,poll=wait(worker)
        assert r['status']=='READY',r
        assert r['pid']!=os.getpid() and r['request_id']==1 and r['mission_version']==1
        assert signature(job.active)==before
        assert signature(r['predicted'])==signature(reference['predicted'])
        for k in ('arrival_time','final_energy_wh'):
            assert abs(r['decision'][k]-reference['decision'][k])<1e-7
        assert r['decision']['candidate'].legs==reference['decision']['candidate'].legs
        a=deepcopy(r['predicted']); assert activate(a,r['decision'],1,1)
        while a.status=='RUNNING' and a.vessel.time<300: a.step(wind)
        assert a.status=='SUCCESS'
        assert abs(a.vessel.time-r['decision']['arrival_time'])<1e-7
        assert abs(a.vessel.battery.energy_wh-r['decision']['final_energy_wh'])<1e-7
        print('Independent pipeline, isolation, regression and rollout: PASSED')
        print({k:r[k] for k in ('prediction_seconds','optimization_seconds','validation_seconds','pipeline_seconds','latency_seconds','pid')},'poll cycles',ticks,'max poll seconds',poll)
        worker.submit(replace(job,request_id=2,latency=120.))
        r,_,_=wait(worker); assert r['status']=='NO_REQUEST',r
        worker.submit(replace(job,request_id=3,settings=dict(speeds=(-1.,))))
        r,_,_=wait(worker); assert r['status']=='ERROR',r
        worker.submit(replace(job,request_id=4))
        r,_,_=wait(worker); assert r['status']=='READY' and r['request_id']==4
        print('No-request handling, exception propagation and recovery: PASSED')
    print('ALL BACKGROUND PLANNING PIPELINE TESTS PASSED')

if __name__=='__main__':
    freeze_support(); main()
