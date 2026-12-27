"""E.5/E.6: two independently prepared missions, retire under genuine load."""
from multiprocessing import freeze_support
from time import monotonic, sleep
import threading
import math
import psutil
from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_mission import MissionConfig
from advanced_qgc_telemetry import translate_snapshot
from coordinate_transform import LocalCoordinateFrame
from async_optimization_worker import WindSnapshot


def main():
    parent = psutil.Process()
    def children():
        found = set()
        for p in parent.children(recursive=True):
            try: found.add((p.pid, p.create_time()))
            except psutil.NoSuchProcess: pass
        return found
    def alive(identity):
        try:
            p = psutil.Process(identity[0])
            return p.is_running() and p.create_time() == identity[1]
        except psutil.NoSuchProcess: return False
    def threads():
        return set(threading.enumerate())
    baseline = children(); baseline_threads = threads()
    d = AdvancedQGCDispatcher(); count = 0; owned_all = set()
    def check(name, ok):
        nonlocal count
        if not ok: raise AssertionError(name)
        count += 1; print('PASS |', name, flush=True)
    def collect(timeout=180):
        end = monotonic()+timeout
        while monotonic()<end:
            reply = d.collect()
            if reply is not None:
                name, result, error = reply
                if error: raise RuntimeError(f'{name}: {error}')
                return result
            sleep(.005)
        raise TimeoutError('Dispatcher operation timed out')
    def command(name,*args):
        d.submit(name,*args); return collect()
    def wait(predicate,timeout=180):
        end=monotonic()+timeout
        while monotonic()<end:
            command('poll'); s=d.get_state()
            if predicate(s): return s
            if s['status'] in ('FAILED','SUCCESS','ABORTED','CLOSED'):
                raise RuntimeError(f'Unexpected terminal state: {s}')
            sleep(.02)
        raise TimeoutError('Expected state not reached')
    try:
        for index, (origin, targets, soc) in enumerate([
            ((54.18,12.09), ((0,15),(10,60)),80.),
            ((54.181,12.091), ((0,20),(15,65)),75.)],1):
            print(f'\n=== CYCLE {index} ===',flush=True)
            frame=LocalCoordinateFrame(*origin)
            config=MissionConfig(origin,tuple(frame.local_to_gps(*p) for p in targets),300.,WindSnapshot(7.,270.),initial_soc=soc)
            command('prepare',config)
            check('Independent preparation ready',wait(lambda s:s['status']=='READY')['status']=='READY')
            before_threads=threads()
            start=command('start')
            check('Start acknowledged',start['status']=='RUNNING')
            check('Fresh mission initial state',start['time_s']==0 and start['waypoint_index']==0 and math.isclose(start['soc_percent'],soc,abs_tol=1e-9))
            check('New mandatory geometry',tuple(start['mandatory_waypoints'])==config.local_targets())
            owned=set()
            def pending(s):
                owned.update(children()-baseline)
                return s['status']=='RUNNING' and s['optimization_pending'] and any(alive(k) for k in owned)
            s=wait(pending,30)
            check('Genuine child observed with pending optimization',bool(owned))
            check('Fresh child identities',not (owned & owned_all))
            owned_all.update(owned)
            print('Observed children:',sorted(owned),flush=True)
            nav_threads=threads()-before_threads
            check('New worker threads observed',bool(nav_threads))
            check('Geographic origin translation',math.dist(frame.gps_to_local(translate_snapshot(s,origin)['telemetry']['latitude'],translate_snapshot(s,origin)['telemetry']['longitude']),(s['vessel']['x'],s['vessel']['y']))<1e-6)
            check('Abort acknowledged',command('abort') is True)
            a=d.get_state()
            check('Aborted with outstanding optimization',a['status']=='ABORTED' and a['optimization_pending'])
            t=monotonic(); d.submit('retire')
            while d.busy:
                owned.update(children()-baseline)
                reply=d.collect()
                if reply is not None:
                    if reply[2]: raise RuntimeError(reply[2])
                    check('Retirement succeeds',reply[1] is True); break
                if monotonic()-t>60: raise TimeoutError('Retirement timed out')
                sleep(.005)
            owned_all.update(owned)
            end=monotonic()+10
            while monotonic()<end and (any(alive(k) for k in owned) or any(th.is_alive() for th in nav_threads)):
                sleep(.02)
            check('Observed children exited',not any(alive(k) for k in owned))
            check('New worker threads exited',not any(th.is_alive() for th in nav_threads))
            check('No new descendants remain',not (children()-baseline))
            check('Retired idle',d.get_state()['status']=='IDLE')
            print(f'Retirement plus observed cleanup: {monotonic()-t:.6f} s',flush=True)
    finally:
        if d.busy: collect()
        check('Shutdown succeeds',command('close') is True)
        check('Closed state',d.get_state()['status']=='CLOSED')
    end=monotonic()+10
    while monotonic()<end and (threads()-baseline_threads or children()-baseline): sleep(.02)
    check('No accumulated observed children',not any(alive(k) for k in owned_all) and not (children()-baseline))
    check('No accumulated threads',not (threads()-baseline_threads))
    print(f'CHECKS PASSED: {count} / 34',flush=True)

if __name__=='__main__':
    freeze_support(); main()
