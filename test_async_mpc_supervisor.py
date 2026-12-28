"""Deterministic scheduling tests; no wall-clock claims."""
from copy import deepcopy
from async_mpc_supervisor import AsyncMPCSupervisor
from async_planning_pipeline import run_pipeline
from async_optimization_worker import WindSnapshot
from safe_route_switching import signature
from test_future_state_predictor import make_active

class ControlledWorker:
    def __init__(self): self.job=None; self.result=None; self.count=0
    def submit(self,job):
        assert self.job is None
        self.job=job; self.count+=1
    def poll(self):
        r=self.result
        if r is not None: self.result=None; self.job=None
        return r
    def finish(self): self.result=run_pipeline(self.job); assert self.result['status']=='READY',self.result

def setup():
    w=WindSnapshot(); a=make_active(w); p=ControlledWorker()
    s=AsyncMPCSupervisor(p,300,interval=30,latency=5,speeds=(1.,),detour_fraction=0.)
    assert s.tick(a,w,1)=='PLANNING'; return a,w,p,s

def advance(a,w,t):
    while a.vessel.time<t-1e-9:
        assert a.status=='RUNNING'; a.step(w,min(.1,t-a.vessel.time))

def main():
    a,w,p,s=setup(); p.finish(); expected=deepcopy(p.result['predicted']); before=signature(a)
    assert s.tick(a,w,1)=='WAIT_ACTIVATION'; assert signature(a)==before
    advance(a,w,expected.vessel.time)
    actual_sig = signature(a)
    predicted_sig = signature(expected)

    # Preserve exact equality for all non-integral fields.
    assert actual_sig[:7] == predicted_sig[:7]
    assert actual_sig[7] is not None
    assert predicted_sig[7] is not None
    assert actual_sig[7][:3] == predicted_sig[7][:3]

    # Only the controller integral permits roundoff.
    import math
    assert math.isclose(
        actual_sig[7][3],
        predicted_sig[7][3],
        rel_tol=0.0,
        abs_tol=1e-12
    )
    s.tick(a,w,1); assert s.events[-1]['status']=='ACCEPTED',s.events
    assert p.count==1
    print('Early result, scheduled activation and no overlapping requests: PASSED')
    a,w,p,s=setup(); p.finish(); advance(a,w,p.result['activation_time']+.1); before=signature(a)
    s.tick(a,w,1); assert s.events[-1]['status']=='REJECTED'; assert signature(a)==before
    print('State mismatch rejection and active route preservation: PASSED')
    a,w,p,s=setup(); p.finish(); advance(a,w,p.result['activation_time']+3); s.tick(a,w,1); assert s.events[-1]['status']=='REJECTED'
    a,w,p,s=setup(); p.finish(); s.tick(a,w,2); assert any(e['status']=='REJECTED' for e in s.events); assert p.count==2


    a, w, p, s = setup()

    p.result = dict(
        request_id=1,
        mission_version=1,
        forecast_revision=0,
        status='ERROR',
        reason='Injected failure'
    )

    before = signature(a)

    s.tick(a, w, 1)

    assert s.events[-1]['status'] == 'REJECTED'
    assert s.events[-1]['reason'] == 'Injected failure'
    assert signature(a) == before
    assert p.count == 1


    a,w,p,s=setup(); p.finish(); a.status='SUCCESS'; assert s.tick(a,w,1)=='TERMINAL'; assert s.candidate is None
    print('Late result, mission version, failure and terminal handling: PASSED')
    print('ALL ASYNCHRONOUS MPC SUPERVISOR TESTS PASSED')

if __name__=='__main__': main()
