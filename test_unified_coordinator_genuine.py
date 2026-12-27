"""Genuine simulation through unified coordinator; no MAVLink sockets."""
from multiprocessing import freeze_support
from time import monotonic, sleep
import math
from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_replacement import MissionReplacementCoordinator
from advanced_qgc_mission_bridge import convert_upload
from advanced_qgc_telemetry import translate_snapshot
from coordinate_transform import LocalCoordinateFrame


def main():
    origin=(54.18,12.09)
    frame=LocalCoordinateFrame(*origin)
    def upload(soc):
        return convert_upload([origin,frame.local_to_gps(0,15),frame.local_to_gps(10,60)],vessel_position=origin,initial_soc=soc,initial_speed_mps=1.,deadline_s=300.,wind_mode='MANUAL',wind_speed=7.,wind_direction=270.)
    d=AdvancedQGCDispatcher(); c=MissionReplacementCoordinator(d); count=0
    def check(label,condition):
        nonlocal count
        if not condition: raise AssertionError(label)
        count+=1; print('PASS |',label,flush=True)
    def wait(predicate,timeout=180,cleanup=False):
        end=monotonic()+timeout
        while monotonic()<end:
            c.tick()
            if c.status=='ERROR' and not cleanup: raise RuntimeError(c.error)
            if predicate(): return
            sleep(.02)
        raise TimeoutError(f'{c.status}: {c.error}')
    def command(name):
        g=c.generation
        check(name+' queued',getattr(c,name)() is True)
        check(name+' no premature ack',c.collect_command_result() is None)
        replies=[]
        def received():
            r=c.collect_command_result()
            if r is not None: replies.append(r)
            return bool(replies)
        wait(received,30)
        r=replies[0]; print('ACK:',r)
        check(name+' accepted for generation',r['command']==name and r['generation']==g and r['accepted'] is True and r['error'] is None)
        check(name+' ack consumed once',c.collect_command_result() is None)
    try:
        check('initial idle',c.status=='IDLE')
        g=c.replace(upload(80)); wait(lambda:c.ready)
        check('genuine preparation ready',c.ready and c.backend_generation==g)
        command('start'); wait(lambda:c.status=='RUNNING')
        check('running snapshot',c.get_state()['status']=='RUNNING')
        wait(lambda:c.get_state()['time_s']>=1.,30)
        command('pause'); wait(lambda:c.status=='PAUSED')
        s=c.get_state(); t=s['time_s']; v=s['vessel']; energy=s['energy_wh']
        end=monotonic()+1.
        while monotonic()<end: c.tick(); sleep(.02)
        s=c.get_state()
        check('paused physical state frozen',s['time_s']==t and s['vessel']==v and s['energy_wh']==energy)
        check('paused reported speed zero',translate_snapshot(s,origin)['telemetry']['reported_speed_mps']==0)
        command('resume'); wait(lambda:c.get_state()['time_s']>t,30)
        check('resume preserves generation',c.generation==g)
        command('abort'); wait(lambda:c.status=='ABORTED')
        check('abort clears displayed route',not translate_snapshot(c.get_state(),origin)['route'])
        check('replacement after abort',c.replace(upload(80))==g+1)
        wait(lambda:c.ready); check('fresh generation ready',c.backend_generation==g+1)
        command('start'); wait(lambda:c.status=='RUNNING')
        pending=False; route=False; last=-1.; progress=0; samples=0; printed=-10.
        end=monotonic()+330
        while monotonic()<end:
            c.tick()
            if c.status=='ERROR': raise RuntimeError(c.error)
            s=c.get_state(); status=s['status']
            if status not in ('RUNNING','SUCCESS'): raise RuntimeError(str(s))
            tr=translate_snapshot(s,origin); p=tr['telemetry']; samples+=1
            assert s['time_s']>=last and s['waypoint_index']>=progress
            assert math.isclose(p['energy_wh'],s['energy_wh'],abs_tol=1e-10)
            pending |= s['optimization_pending']; route |= bool(tr['route'])
            last=s['time_s']; progress=s['waypoint_index']
            if last-printed>=5 or status=='SUCCESS':
                print(f'TICK | t={last:.2f} | {status} | WP={progress}/2 | energy={s["energy_wh"]:.9f}'); printed=last
            if status=='SUCCESS': break
            sleep(.05)
        check('natural success',s['status']=='SUCCESS')
        check('both arrivals',progress==2)
        check('deadline respected',last<=300.)
        check('genuine optimization pending',pending)
        check('active route observed',route)
        check('repeated telemetry',samples>1)
        check('terminal route empty',not tr['route'])
        print('FINAL STATE:',s); print('FINAL DIAGNOSTICS:',c.get_diagnostics())
        check('replacement after success',c.replace(upload(75))==g+2)
        wait(lambda:c.ready)
        check('third mission ready',c.backend_generation==g+2 and c.upload.config.initial_soc==75)
        c.clear(); wait(lambda:c.status=='IDLE')
        check('clear retires mission',c.upload is None and c.backend_generation is None)
    finally:
        c.close(); wait(lambda:c.status=='CLOSED',180,True)
        check('coordinator closed',c.get_state()['status']=='CLOSED')
        check('no outstanding dispatcher operation',not d.busy)
    print('GENUINE CHECKS PASSED:',count)

if __name__=='__main__':
    freeze_support(); main()
