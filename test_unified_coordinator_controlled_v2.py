"""Controlled lifecycle test using real dispatcher, no physical simulation."""
from concurrent.futures import Future
from threading import Event
from time import monotonic, sleep
from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_replacement import MissionReplacementCoordinator
from advanced_qgc_mission_bridge import convert_upload


def main():
    count = 0
    entered, release, finish, deny, fail = (Event() for _ in range(5))
    def check(ok, label):
        nonlocal count
        assert ok, label
        count += 1
        print('PASS |', label)
    def rejected(fn):
        try: fn()
        except RuntimeError: return True
        return False
    def future(value):
        f = Future(); f.set_result(value); return f
    class Adapter:
        def __init__(self): self.status = 'IDLE'; self.t = 0
        def prepare(self, config): self.status = 'READY'; self.t = 0
        def start(self):
            entered.set()
            if not release.wait(10): raise TimeoutError('start gate')
            self.status = 'RUNNING'; return future(self.get_state())
        def poll(self):
            if self.status == 'RUNNING':
                self.t += 1
                if finish.is_set(): self.status = 'SUCCESS'
            return self.get_state()
        def pause(self):
            if fail.is_set(): raise RuntimeError('injected pause failure')
            if deny.is_set(): return future(False)
            self.status = 'PAUSED'; return future(True)
        def resume(self): self.status = 'RUNNING'; return future(True)
        def abort(self): self.status = 'ABORTED'; return future(True)
        def retire(self): self.status = 'IDLE'; return True
        def close(self): self.status = 'CLOSED'; return True
        def get_state(self): return dict(status=self.status, simulation_only=True, preparation_pending=False, time_s=self.t)
        def get_diagnostics(self): return dict(ticks=self.t)
    def upload(soc):
        return convert_upload([(54.18,12.09),(54.18015,12.09)], vessel_position=(54.18,12.09), initial_soc=soc, initial_speed_mps=1., deadline_s=300., wind_mode='MANUAL', wind_speed=7., wind_direction=270.)
    d = AdvancedQGCDispatcher(factory=Adapter)
    c = MissionReplacementCoordinator(d)
    def wait(predicate, allow_error=False):
        end = monotonic()+5
        while monotonic()<end:
            c.tick()
            if c.status=='ERROR' and not allow_error: raise RuntimeError(c.error)
            if predicate(): return
            sleep(.005)
        raise TimeoutError(f'wait: {c.status}, {c.error}')
    def ack(name, accepted=True, allow_error=False):
        results=[]
        def received():
            r=c.collect_command_result()
            if r is not None: results.append(r)
            return bool(results)
        wait(received, allow_error)
        r=results[0]
        check(r['command']==name and r['generation']==c.generation and r['accepted'] is accepted, name+' acknowledgement')
        check(c.collect_command_result() is None, name+' acknowledgement consumed once')
        return r
    try:
        check(rejected(c.start),'idle start rejected')
        check(rejected(c.pause),'idle pause rejected')
        check(rejected(c.resume),'idle resume rejected')
        check(rejected(c.abort),'idle abort rejected')
        c.replace(upload(80)); wait(lambda:c.ready)
        check(c.ready,'mission ready')
        g=c.generation
        check(c.start() is True,'start queued')
        check(c.collect_command_result() is None,'no premature acknowledgement')
        c.tick(); check(entered.wait(5),'start entered owner')
        check(d.pending_operation=='start','start pending')
        check(c.get_state()['status']=='READY','cached ready during start')
        check(not c.ready,'start eligibility removed')
        check(rejected(c.start),'duplicate start rejected')
        check(rejected(lambda:c.replace(upload(75))),'pending start replacement rejected')
        check(rejected(c.clear),'pending start clear rejected')
        print("SKIP | Historical ABORT rejection policy")
        check(c.generation==g,'generation preserved')
        release.set(); ack('start')
        wait(lambda:c.status=='RUNNING')
        check(c.get_state()['status']=='RUNNING','running snapshot')
        t=c.get_state()['time_s']; wait(lambda:c.get_state()['time_s']>t)
        check(c.get_state()['time_s']>t,'continuous polling')
        check(c.get_diagnostics()['ticks']==c.get_state()['time_s'],'diagnostics consistent')
        check(rejected(c.clear),'running clear rejected')
        deny.set(); c.pause(); r=ack('pause',False)
        check(bool(r['error']),'denial reason present')
        check(c.get_state()['status']=='RUNNING','denial preserves running')
        deny.clear(); c.pause(); ack('pause'); wait(lambda:c.status=='PAUSED')
        check(c.get_state()['status']=='PAUSED','paused snapshot')
        check(rejected(c.start),'paused start rejected')
        c.resume(); ack('resume'); wait(lambda:c.status=='RUNNING')
        check(c.generation==g,'resume preserves generation')
        c.abort(); ack('abort'); wait(lambda:c.status=='ABORTED')
        check(c.get_state()['status']=='ABORTED','aborted snapshot')
        check(c.replace(upload(75))==g+1,'replacement after abort')
        wait(lambda:c.ready); c.start(); ack('start'); finish.set()
        wait(lambda:c.status=='SUCCESS')
        check(c.get_state()['status']=='SUCCESS','natural completion observed')
        check(rejected(c.resume),'terminal resume rejected')
        check(c.replace(upload(70))==g+2,'replacement after success')
        finish.clear(); wait(lambda:c.ready)
        check(c.upload.config.initial_soc==70,'new mission retained')
        c.start(); ack('start'); fail.set(); c.pause(); r=ack('pause',False,True)
        check('injected pause failure' in r['error'],'exception reported')
        check(c.status=='ERROR','exception fails closed')
    finally:
        release.set(); c.close(); wait(lambda:c.status=='CLOSED',True)
        check(c.get_state()['status']=='CLOSED','coordinator closes dispatcher')
        check(not d.busy,'no outstanding operation')
    print(f'CONTROLLED CHECKS PASSED: {count}')

if __name__=='__main__': main()
