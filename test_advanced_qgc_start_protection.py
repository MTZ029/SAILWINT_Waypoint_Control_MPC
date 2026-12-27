"""Controlled dispatcher START race regression; simulation only."""
import threading
import time
from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_mission_bridge import convert_upload
from advanced_qgc_replacement import MissionReplacementCoordinator


def main():
    checks = 0
    def check(condition, name):
        nonlocal checks
        assert condition, name
        checks += 1
        print('PASS |', name)
    def rejected(action):
        try:
            action()
        except RuntimeError:
            return True
        return False
    entered, release = threading.Event(), threading.Event()
    class ControlledAdapter:
        def __init__(self): self.status = 'IDLE'
        def prepare(self, config): self.status = 'READY'
        def start(self):
            entered.set()
            if not release.wait(15): raise TimeoutError('START gate expired')
            self.status = 'RUNNING'
            return True
        def pause(self): self.status = 'PAUSED'; return True
        def abort(self): self.status = 'ABORTED'; return True
        def retire(self): self.status = 'IDLE'; return True
        def close(self): self.status = 'CLOSED'; return True
        def get_state(self):
            return dict(status=self.status, simulation_only=True, preparation_pending=False)
        def get_diagnostics(self): return {}
    def upload(soc):
        return convert_upload([(54.18,12.09),(54.18015,12.09)], vessel_position=(54.18,12.09), initial_soc=soc, initial_speed_mps=1., deadline_s=300., wind_mode='MANUAL', wind_speed=7., wind_direction=270.)
    d = AdvancedQGCDispatcher(factory=ControlledAdapter)
    c = MissionReplacementCoordinator(d)
    def collect():
        deadline = time.monotonic()+5
        while time.monotonic()<deadline:
            result=d.collect()
            if result is not None: return result
            time.sleep(.005)
        raise TimeoutError('Collection timeout')
    def ready():
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            c.tick()
            if c.status=='ERROR': raise RuntimeError(c.error)
            if c.ready: return
            time.sleep(.005)
        raise TimeoutError('Readiness timeout')
    try:
        check(d.pending_operation is None,'Initially no pending operation')
        a,b=upload(80.),upload(75.)
        c.replace(a); ready()
        check(c.ready,'Mission A ready')
        g=c.generation
        d.submit('start')
        check(entered.wait(5),'START entered background owner')
        check(d.busy,'Dispatcher busy')
        check(d.pending_operation=='start','Pending START exposed')
        check(d.get_state()['status']=='READY','Cached state still READY')
        check(not c.ready,'Duplicate start eligibility removed')
        check(rejected(lambda:c.replace(b)),'Replacement during START rejected')
        check(rejected(c.clear),'Clear during START rejected')
        check(c.generation==g,'Rejected requests preserve generation')
        check(c.backend_generation==g,'Backend generation preserved')
        check(c.upload.config.initial_soc==80.,'Original mission retained')
        check(c.status=='READY','Coordinator status preserved')
        release.set()
        check(collect()==('start',True,None),'START acknowledged')
        check(d.pending_operation is None,'Completed operation cleared')
        check(d.get_state()['status']=='RUNNING','Running state published')
        check(rejected(lambda:c.replace(b)),'Running replacement rejected')
        check(rejected(c.clear),'Running clear rejected')
        d.submit('pause')
        check(collect()==('pause',True,None),'Pause acknowledged')
        check(d.get_state()['status']=='PAUSED','Paused state published')
        check(rejected(lambda:c.replace(b)),'Paused replacement rejected')
        check(rejected(c.clear),'Paused clear rejected')
        check(c.generation==g,'Active mission identity preserved')
        d.submit('abort')
        check(collect()==('abort',True,None),'Abort acknowledged')
        check(d.get_state()['status']=='ABORTED','Aborted state published')
        check(c.replace(b)==g+1,'Replacement accepted after abort')
        ready()
        check(c.ready,'Replacement becomes ready')
        check(c.upload.config.initial_soc==75.,'Correct replacement retained')
        check(c.backend_generation==c.generation,'Replacement identity matches')
    finally:
        release.set()
        if d.busy: collect()
        d.submit('close')
        check(collect()==('close',True,None),'Dispatcher closed')
    print(f'\nCHECKS PASSED: {checks} / 30')
    assert checks==30

if __name__=='__main__':
    main()
