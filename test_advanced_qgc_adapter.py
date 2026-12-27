"""Lifecycle checks with genuine preparation and controlled optimizer responses."""
from multiprocessing import freeze_support
from threading import Event
from time import monotonic, sleep
from advanced_qgc_adapter import AdvancedQGCAdapter
from advanced_qgc_mission import MissionConfig, prepare_mission
from coordinate_transform import LocalCoordinateFrame
from async_optimization_worker import WindSnapshot
from test_advanced_vessel_worker import ControlledWorker

class Optimizer(ControlledWorker):
    def close(self, timeout=None):
        self.closed = True
        return True

def main():
    count = 0
    def check(name, condition):
        nonlocal count
        assert condition, name
        count += 1
        print('PASS |', name, flush=True)
    def wait(predicate, timeout=120):
        end = monotonic()+timeout
        while monotonic()<end:
            if predicate(): return True
            sleep(.02)
        return False
    origin=(54.18,12.09)
    frame=LocalCoordinateFrame(*origin)
    config=MissionConfig(origin,tuple(frame.local_to_gps(*p) for p in ((0,15),(10,60))),300.,WindSnapshot(7.,270.))
    gate=Event()
    entered=Event()
    cached=[]
    optimizers=[]
    def prepare(c):
        entered.set()
        if not gate.wait(10): raise RuntimeError('Test gate timeout')
        if not cached: cached.append(prepare_mission(c))
        return cached[0]
    def factory():
        o=Optimizer(); o.closed=False; optimizers.append(o); return o
    a=AdvancedQGCAdapter(prepare,factory)
    try:
        check('Initial idle',a.get_state()['status']=='IDLE')
        a.prepare(config)
        check('Preparation runs in background',entered.wait(2))
        check('Preparing visible while blocked',a.poll()['status']=='PREPARING')
        try: a.prepare(config)
        except RuntimeError: check('Overlapping preparation rejected',True)
        else: check('Overlapping preparation rejected',False)
        check('Abort preparation accepted',a.abort() is True)
        gate.set()
        check('Discarded preparation drains',wait(lambda:not a.poll()['preparation_pending']))
        check('Late result cannot resurrect mission',a.get_state()['status']=='ABORTED')
        a.prepare(config)
        check('Prepared mission ready',wait(lambda:a.poll()['status']=='READY'))
        check('Start acknowledged',a.start().result(5)['status']=='RUNNING')
        check('Physics advances',wait(lambda:a.get_state()['time_s']>=.3,5))
        check('Pause acknowledged',a.pause().result(5) is True)
        before=a.get_state(); sleep(.3); after=a.get_state()
        check('Paused physics frozen',before['vessel']==after['vessel'] and before['time_s']==after['time_s'])
        check('Resume acknowledged',a.resume().result(5) is True)
        check('Abort acknowledged',a.abort().result(5) is True)
        check('Abort visible',a.get_state()['status']=='ABORTED')
        check('Aborted mission cannot resume',a.resume().result(5) is False)
        check('Retirement succeeds',a.retire())
        check('Optimizer closed',optimizers[0].closed)
        a.prepare(config)
        check('Second mission ready',wait(lambda:a.poll()['status']=='READY'))
        check('Second mission starts',a.start().result(5)['status']=='RUNNING')
        check('Fresh optimizer',len(optimizers)==2 and optimizers[0] is not optimizers[1])
    finally:
        gate.set()
        closed=a.close()
    check('Shutdown succeeds',closed)
    check('All optimizers closed',all(o.closed for o in optimizers))
    check('Repeated shutdown safe',a.close())
    check('Closed state',a.get_state()['status']=='CLOSED')
    def fail(c): raise ValueError('Injected preparation failure')
    b=AdvancedQGCAdapter(fail,factory)
    try:
        b.prepare(config)
        check('Preparation exception propagated',wait(lambda:b.poll()['status']=='FAILED'))
        check('Failure reason preserved','Injected preparation failure' in b.get_state()['reason'])
    finally: b.close()
    print(f'CHECKS PASSED: {count} / 27',flush=True)
    assert count==27

if __name__=='__main__':
    freeze_support(); main()
