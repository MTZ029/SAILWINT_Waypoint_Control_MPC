"""17.8.2D.4: independent OS cleanup, simulation only."""
import multiprocessing
import time
import psutil
from pathlib import Path
from datetime import datetime
from advanced_vessel_worker import AdvancedVesselWorker
from recoverable_planning_pipeline import RecoverablePlanningPipeline
from worker_timeout_policy import WorkerTimeoutParameters
from energy_spatial_comparison import common_plan, CoupledVessel, forecast, TARGETS, DEADLINE
from test_advanced_vessel_worker import physical
from test_advanced_threaded_mission import save_csv, save_json

results = []
parent = psutil.Process()

def check(name, condition):
    passed = bool(condition)
    results.append(dict(check=name, passed=passed))
    print(f"{'PASS' if passed else 'FAIL'} | {name}", flush=True)
    return passed

def require(name, condition):
    if not check(name, condition):
        raise AssertionError(name)

def inventory():
    found = {}
    for p in parent.children(recursive=True):
        try:
            identity = (p.pid, p.create_time())
            found[identity] = dict(pid=p.pid, creation_time=identity[1], name=p.name())
        except psutil.NoSuchProcess:
            pass
    return found

def alive(identity):
    try:
        p = psutil.Process(identity[0])
        return p.is_running() and p.create_time() == identity[1]
    except psutil.NoSuchProcess:
        return False

def wait_for(predicate, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        value = predicate()
        if value:
            return value
        time.sleep(.02)
    raise TimeoutError('Observation deadline exceeded')

def cycle(initial, legs, baseline, report, index):
    print(f'\n=== FULL LOAD CLEANUP CYCLE {index} ===', flush=True)
    optimizer = RecoverablePlanningPipeline(parameters=WorkerTimeoutParameters(
        hard_timeout_s=40., retry_delay_s=2., maximum_consecutive_recoveries=3))
    worker = None
    owned = {}
    report['cycle'] = index
    def observe():
        owned.update({k:v for k,v in inventory().items() if k not in baseline})
        report['observed_children'] = list(owned.values())
        return owned
    try:
        worker = AdvancedVesselWorker(optimizer, interval=30., latency=15.,
            threshold_wh=.05, adaptive_latency=True, speeds=(.5,1.,2.),
            beam_width=3, detour_fraction=.25, samples=2, horizon=30., reserve=10.)
        require('Navigation ready', worker.wait_ready(timeout=5.))
        vessel = CoupledVessel(initial, initial_soc=80)
        worker.start_mission(vessel, legs, forecast('stationary_field',0.), DEADLINE).result(timeout=5.)
        require('Mission running', worker.get_state()['status']=='RUNNING')
        def pending_child():
            observe()
            s = worker.get_state()
            return s if owned and s['optimization_pending'] and optimizer.state=='RUNNING' else None
        pending = wait_for(pending_child, 10.)
        require('Independent child observed during pending optimization', any(alive(k) for k in owned))
        print('Observed children:', list(owned.values()), flush=True)
        wait_for(lambda: worker.get_state()['time_s'] >= pending['time_s']+.2-1e-8, 5.)
        require('Navigation progresses with optimization pending', worker.get_state()['optimization_pending'])
        start = time.perf_counter()
        worker.abort().result(timeout=5.)
        report['abort_ack_ms'] = (time.perf_counter()-start)*1000
        aborted = worker.get_state()
        require('Mission aborted', aborted['status']=='ABORTED')
        require('Mission identity invalidated', aborted['mission_version']==pending['mission_version']+1)
        time.sleep(.2)
        require('Aborted physics frozen', physical(worker.get_state())==physical(aborted))
        require('No activation after abort', worker.get_state()['route_activations']==aborted['route_activations'])
        report['aborted_state'] = worker.get_state()
        report['diagnostics'] = worker.get_diagnostics()
        observe()
        report['alive_after_abort'] = [v for k,v in owned.items() if alive(k)]
    finally:
        closed = worker is None
        if worker is not None:
            start = time.perf_counter()
            closed = worker.close(timeout=5.)
            report['navigation_close_s'] = time.perf_counter()-start
            check('Navigation close completed', closed)
            check('Navigation thread terminated', not worker.is_alive)
            closed = closed and not worker.is_alive
        if closed:
            observe()
            report['pipeline_state_before_close'] = optimizer.state
            check('Outstanding optimization at pipeline shutdown', optimizer.state=='RUNNING')
            check('Owned child alive before pipeline shutdown', any(alive(k) for k in owned))
            start = time.perf_counter()
            optimizer.close()
            report['pipeline_close_s'] = time.perf_counter()-start
            check('Pipeline reports CLOSED', optimizer.state=='CLOSED')
            end = time.monotonic()+10.
            while True:
                observe()
                survivors = [v for k,v in owned.items() if alive(k)]
                if not survivors or time.monotonic()>=end:
                    break
                time.sleep(.02)
            report['shutdown_to_exit_s'] = time.perf_counter()-start
            report['survivors'] = survivors
            check('All observed new children exited', not survivors)
            check('No new descendants remain', not (inventory().keys()-baseline.keys()))
            check('Shutdown to observed exit within 10 seconds', report['shutdown_to_exit_s']<10.)
            optimizer.close()
            check('Repeated close harmless', optimizer.state=='CLOSED')
            print('Cleanup timing:', {k:v for k,v in report.items() if k.endswith('_s')}, flush=True)
        else:
            check('Safe pipeline shutdown possible', False)

def main():
    root = Path('data/advanced_full_load_cleanup')/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    root.mkdir(parents=True, exist_ok=False)
    reports = []
    baseline = inventory()
    try:
        initial, legs, predicted, solve = common_plan('stationary_field')
        print('Initial solve [s]:', solve, 'Predicted energy [Wh]:', predicted)
        require('Mandatory waypoints preserved', tuple(l.end for l in legs if l.mandatory)==TARGETS)
        for index in (1,2):
            report = {}
            reports.append(report)
            cycle(initial, legs, baseline, report, index)
            require('Cycle completed without failed checks', all(r['passed'] for r in results))
        check('No accumulated child processes', not (inventory().keys()-baseline.keys()))
    finally:
        save_json(root/'process_report.json', dict(baseline=list(baseline.values()), cycles=reports))
        save_csv(root/'checks.csv', results)
        save_json(root/'validation.json', dict(passed=sum(r['passed'] for r in results), total=len(results), success=bool(results) and all(r['passed'] for r in results)))
        print('Results saved to:', root.resolve())
        print(f"CHECKS PASSED: {sum(r['passed'] for r in results)} / {len(results)}")
    if not all(r['passed'] for r in results):
        raise SystemExit(1)

if __name__=='__main__':
    multiprocessing.freeze_support()
    main()
