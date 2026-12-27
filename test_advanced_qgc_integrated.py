"""E.1/E.2: genuine integrated simulation, no transport."""
from multiprocessing import freeze_support
from time import monotonic, sleep
import math
from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_mission import MissionConfig
from advanced_qgc_telemetry import translate_snapshot
from coordinate_transform import LocalCoordinateFrame
from async_optimization_worker import WindSnapshot


def main():
    d = AdvancedQGCDispatcher()
    count = 0
    origin = (54.18, 12.09)
    frame = LocalCoordinateFrame(*origin)
    config = MissionConfig(origin, tuple(frame.local_to_gps(*p) for p in ((0,15),(10,60))), 300., WindSnapshot(7.,270.))
    def check(name, ok):
        nonlocal count
        if not ok: raise AssertionError(name)
        count += 1
        print('PASS |', name, flush=True)
    def collect(timeout=15):
        end = monotonic()+timeout
        while monotonic()<end:
            reply = d.collect()
            if reply is not None:
                name, result, error = reply
                if error: raise RuntimeError(f'{name}: {error}')
                return result
            sleep(.01)
        raise TimeoutError('Dispatcher operation timed out')
    def command(name,*args,timeout=15):
        d.submit(name,*args)
        return collect(timeout)
    try:
        check('Initial idle', d.get_state()['status']=='IDLE')
        command('prepare',config)
        check('Preparation submitted',d.get_state()['status'] in ('PREPARING','READY'))
        end=monotonic()+180
        while d.get_state()['status']=='PREPARING' and monotonic()<end:
            command('poll'); sleep(.1)
        check('Genuine preparation ready',d.get_state()['status']=='READY')
        result=command('start')
        check('Start acknowledged',result['status']=='RUNNING')
        seen_pending=False; samples=0; last_time=-1.; last_progress=0; last_print=-10.; active_route=False
        end=monotonic()+330
        while monotonic()<end:
            command('poll')
            s=d.get_state(); t=translate_snapshot(s,origin); status=s['status']
            if status not in ('RUNNING','SUCCESS'):
                raise RuntimeError(f'Unexpected mission state: {s}')
            p=t['telemetry']; samples+=1
            assert s['time_s']>=last_time and s['waypoint_index']>=last_progress, 'Nonmonotonic time or progress'
            assert p['waypoint_index']==s['waypoint_index'] and p['waypoint_count']==2
            assert math.isclose(p['energy_wh'],s['energy_wh'],abs_tol=1e-10)
            assert math.isclose(p['net_consumption_wh'],800.-s['energy_wh'],abs_tol=1e-8)
            for key in ('optimization_pending','candidate_pending','route_activations'):
                assert key in s and p[key]==s[key], f'Diagnostic mismatch: {key}'
            xy=frame.gps_to_local(p['latitude'],p['longitude'])
            assert math.dist(xy,(s['vessel']['x'],s['vessel']['y']))<1e-6
            if status=='RUNNING' and t['route']:
                active_route=True
                assert t['route'][0]=={'latitude':p['latitude'],'longitude':p['longitude']}
            seen_pending |= s['optimization_pending']
            last_time=s['time_s']; last_progress=s['waypoint_index']
            if last_time-last_print>=5 or status=='SUCCESS':
                print(f'TICK | t={last_time:.2f} | status={status} | WP={last_progress}/2 | energy={p["energy_wh"]:.9f} | pending={s["optimization_pending"]} | activations={s["route_activations"]}',flush=True)
                last_print=last_time
            if status=='SUCCESS': break
            sleep(.1)
        check('Mission successful',s['status']=='SUCCESS')
        check('Both mandatory arrivals',s['waypoint_index']==2)
        check('Deadline respected',s['time_s']<=config.deadline_s)
        check('Genuine optimization pending observed',seen_pending)
        check('Active geographic route observed',active_route)
        check('Repeated telemetry consistency',samples>1)
        check('Terminal route cleared',not t['route'])
        print('FINAL STATE:',s,flush=True)
        print('FINAL DIAGNOSTICS:',d.get_diagnostics(),flush=True)
        check('Retirement succeeds',command('retire',timeout=60) is True)
        check('Retired idle',d.get_state()['status']=='IDLE')
    finally:
        if d.busy: collect(180)
        closed=command('close',timeout=180)
        check('Shutdown succeeds',closed is True)
        check('Closed state',d.get_state()['status']=='CLOSED')
    print(f'CHECKS PASSED: {count} / 15',flush=True)

if __name__=='__main__':
    freeze_support()
    main()
