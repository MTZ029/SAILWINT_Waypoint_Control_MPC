"""Repeat controlled replacement scenarios after START protection patch."""
import threading
import time
from advanced_qgc_adapter import AdvancedQGCAdapter
from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_mission_bridge import convert_upload
from advanced_qgc_replacement import MissionReplacementCoordinator


def run(campaign):
    checks = 0
    history = []
    entered, release = threading.Event(), threading.Event()
    gated = {80} if campaign == 1 else {80, 60, 50}
    def prepare(config):
        soc = config.initial_soc
        history.append(soc)
        if soc in gated:
            entered.set()
            if not release.wait(15):
                raise TimeoutError('Gate expired')
        if campaign == 2 and soc in (60, 40):
            raise RuntimeError('Injected preparation failure')
        return config
    d = AdvancedQGCDispatcher(factory=lambda: AdvancedQGCAdapter(prepare=prepare))
    c = MissionReplacementCoordinator(d)
    def check(value, label):
        nonlocal checks
        assert value, label
        checks += 1
        print('PASS |', label)
    def upload(soc):
        return convert_upload([(54.18,12.09),(54.18015,12.09)], vessel_position=(54.18,12.09), initial_soc=soc, initial_speed_mps=1., deadline_s=300., wind_mode='MANUAL', wind_speed=7., wind_direction=270.)
    def wait(predicate):
        deadline = time.monotonic()+10
        while time.monotonic()<deadline:
            c.tick()
            if c.status=='ERROR':
                raise RuntimeError(c.error)
            if predicate(): return
            time.sleep(.005)
        raise TimeoutError((c.status,d.get_state()))
    def idle(): return c.status=='IDLE' and not d.busy and d.get_state()['status']=='IDLE'
    def aborted(): return d.get_state()['status']=='ABORTED'
    def pending(): return d.get_state()['preparation_pending']
    def gate():
        wait(lambda: entered.is_set() and d.get_state()['status']=='PREPARING')
    def reset(): entered.clear(); release.clear()
    def ready(): wait(lambda:c.ready)
    try:
        if campaign==1:
            check(idle(),'Initial idle')
            check(c.replace(upload(80))==1,'A generation')
            gate(); check(entered.is_set(),'A entered')
            check(c.replace(upload(75))==2,'B supersedes A')
            check(not c.ready,'A ineligible')
            check(c.replace(upload(70))==3,'C supersedes B')
            wait(aborted); check(not c.ready,'Aborted A ineligible')
            check(pending(),'Obsolete job pending')
            check(history==[80],'B skipped')
            release.set(); ready()
            check(history==[80,70],'Latest prepared')
            check(c.upload.config.initial_soc==70,'C configuration')
            check(c.ready and c.backend_generation==3,'Latest eligible')
            try: c.replace(None)
            except TypeError: invalid=True
            else: invalid=False
            check(invalid,'Invalid replacement rejected')
            check(c.generation==3 and c.ready,'Invalid replacement preserves mission')
            check(c.clear()==4,'Clear advances generation')
            check(not c.ready,'Clear removes eligibility')
            wait(idle); check(idle(),'Backend idle')
            check(c.upload is None and c.backend_generation is None,'References cleared')
            check(c.replace(upload(75))==5,'Fresh upload')
            ready(); check(history==[80,70,75],'Fresh preparation independent')
            assert c.clear()==6
            wait(idle); check(idle() and not c.ready,'Repeated clear')
        else:
            c.replace(upload(80)); gate(); check(entered.is_set(),'Preparation entered')
            c.clear(); check(not c.ready,'Clear removes eligibility')
            wait(aborted); check(pending(),'Obsolete job pending')
            release.set(); wait(idle); check(idle(),'Clear drains preparation')
            check(c.upload is None and c.backend_generation is None,'References removed')
            check(not c.ready,'Late success cannot resurrect mission')
            reset(); c.replace(upload(60)); gate(); check(entered.is_set(),'Failing preparation entered')
            c.replace(upload(70)); check(not c.ready,'Replacement invalidates old mission')
            wait(aborted); check(pending(),'Obsolete failure awaiting drain')
            release.set(); ready(); check(c.ready,'Ready after obsolete failure')
            check(c.error is None,'Obsolete failure discarded')
            check(c.upload.config.initial_soc==70,'Correct replacement retained')
            old=c.generation; c.replace(upload(75)); check(c.generation==old+1,'Ready replacement generation')
            check(not c.ready,'Old ready mission ineligible')
            ready(); check(c.backend_generation==c.generation,'Backend identity matches')
            check(c.upload.config.initial_soc==75,'New ready mission retained')
            check(history[-2:]==[70,75],'Independent preparation')
            c.replace(upload(40)); wait(lambda:c.status=='FAILED' and not d.busy)
            check(c.status=='FAILED','Current failure visible')
            check(not c.ready,'Failed mission ineligible')
            check('Injected preparation failure' in c.error,'Failure reason preserved')
            c.replace(upload(65)); ready(); check(c.ready,'Recovery after failure')
            check(c.error is None,'Old failure cleared')
            c.clear(); wait(idle); check(idle(),'Ready mission cleared')
            count=len(history); c.clear(); wait(idle); check(idle(),'Empty clear idle')
            check(len(history)==count,'Empty clear no preparation')
            reset(); c.replace(upload(50)); gate(); check(entered.is_set(),'New gated preparation entered')
            c.clear(); wait(aborted); check(pending(),'Clear awaiting obsolete preparation')
            c.replace(upload(85)); check(not c.ready,'Upload waits for pending clear')
            release.set(); ready(); check(c.upload.config.initial_soc==85,'Latest upload supersedes clear')
            check(c.backend_generation==c.generation,'Final identity correct')
            check(history==[80,60,70,75,40,65,50,85],'Exact preparation history')
            c.clear(); wait(idle); check(idle() and not c.ready,'Final clean idle')
            assert c.generation==13
    finally:
        release.set()
        deadline=time.monotonic()+10
        while d.busy:
            d.collect(); assert time.monotonic()<deadline; time.sleep(.005)
        d.submit('close'); deadline=time.monotonic()+10; result=None
        while d.busy:
            result=d.collect(); assert time.monotonic()<deadline; time.sleep(.005)
        check(result==('close',True,None) and d.get_state()['status']=='CLOSED','Dispatcher closed')
    expected=22 if campaign==1 else 33
    print('PREPARATION HISTORY:',history,'GENERATION:',c.generation)
    print(f'CAMPAIGN {campaign}: {checks}/{expected}')
    assert checks==expected
    return checks

if __name__=='__main__':
    total=run(1)+run(2)
    print(f'REGRESSION CHECKS PASSED: {total}/55')
