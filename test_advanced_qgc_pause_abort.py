"""E.3/E.4: genuine dispatcher pause/resume and abort under load."""
from multiprocessing import freeze_support
from time import monotonic, sleep
from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_mission import MissionConfig
from advanced_qgc_telemetry import translate_snapshot
from coordinate_transform import LocalCoordinateFrame
from async_optimization_worker import WindSnapshot


def main():
    d=AdvancedQGCDispatcher()
    origin=(54.18,12.09)
    frame=LocalCoordinateFrame(*origin)
    config=MissionConfig(origin,tuple(frame.local_to_gps(*p) for p in ((0,15),(10,60))),300.,WindSnapshot(7.,270.))
    count=0
    def check(name, ok):
        nonlocal count
        if not ok: raise AssertionError(name)
        count+=1
        print('PASS |',name,flush=True)
    def collect(timeout=15):
        end=monotonic()+timeout
        while monotonic()<end:
            reply=d.collect()
            if reply is not None:
                name,result,error=reply
                if error: raise RuntimeError(f'{name}: {error}')
                return result
            sleep(.005)
        raise TimeoutError('Dispatcher operation timed out')
    def command(name,*args,timeout=15):
        d.submit(name,*args)
        return collect(timeout)
    def poll():
        command('poll')
        return d.get_state()
    def wait(predicate,timeout=60):
        end=monotonic()+timeout
        while monotonic()<end:
            s=poll()
            if predicate(s): return s
            if s['status'] in ('FAILED','SUCCESS','ABORTED','CLOSED'):
                raise RuntimeError(f'Unexpected terminal state: {s}')
            sleep(.02)
        raise TimeoutError('Expected state not reached')
    def physical(s):
        return (s['time_s'],s['vessel'],s['energy_wh'],s['waypoint_index'])
    def timed(name):
        start=monotonic(); result=command(name); elapsed=monotonic()-start
        print(f'ACK | {name} | {elapsed*1000:.3f} ms',flush=True)
        return result
    def drain():
        end=monotonic()+90
        while monotonic()<end:
            s=poll()
            if not s['optimization_pending']: return s
            sleep(.05)
        raise TimeoutError('Optimization did not drain')
    try:
        command('prepare',config)
        check('Genuine preparation ready',wait(lambda s:s['status']=='READY',180)['status']=='READY')
        check('Start acknowledged',command('start')['status']=='RUNNING')
        s=wait(lambda s:s['status']=='RUNNING' and s['optimization_pending'])
        check('Optimization pending before pause',s['optimization_pending'])
        check('Pause acknowledged',timed('pause') is True)
        p=d.get_state()
        check('Paused state',p['status']=='PAUSED')
        t=translate_snapshot(p,origin)
        check('Paused route retained',bool(t['route']))
        check('Paused reported speed zero',t['telemetry']['reported_speed_mps']==0.)
        q=drain()
        sleep(.3); q=poll()
        check('Paused physics frozen',physical(p)==physical(q))
        check('No activation during pause',p['route_activations']==q['route_activations'])
        check('Resume acknowledged',timed('resume') is True)
        r=wait(lambda s:s['status']=='RUNNING' and s['time_s']>p['time_s'] and s['optimization_pending'])
        check('Physics advances after resume',r['time_s']>p['time_s'])
        check('New optimization pending before abort',r['optimization_pending'])
        check('Abort acknowledged',timed('abort') is True)
        a=d.get_state()
        check('Aborted state',a['status']=='ABORTED')
        check('Aborted route cleared',not translate_snapshot(a,origin)['route'])
        b=drain(); sleep(.3); b=poll()
        check('Aborted physics frozen',physical(a)==physical(b))
        check('No activation after abort',a['route_activations']==b['route_activations'])
        check('Abort cannot resume',command('resume') is False)
        print('FINAL STATE:',b,flush=True)
        print('FINAL DIAGNOSTICS:',d.get_diagnostics(),flush=True)
        check('Retirement succeeds',command('retire',timeout=60) is True)
        check('Retired idle',d.get_state()['status']=='IDLE')
    finally:
        if d.busy: collect(180)
        check('Shutdown succeeds',command('close',timeout=180) is True)
        check('Closed state',d.get_state()['status']=='CLOSED')
    print(f'CHECKS PASSED: {count} / 22',flush=True)

if __name__=='__main__':
    freeze_support()
    main()
