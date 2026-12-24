"""Simulation-only worker: one thread owns the incremental controller.
Commands are FIFO and applied between controller calls. Simulation time freezes
while planning. Telemetry reads never acquire a lock held by the optimizer.
"""
import math
import queue
import threading
import time


class VesselWorker:
    def __init__(self, controller, simulation_rate=10.0, dt=0.1):
        if not all(math.isfinite(v) and v > 0 for v in (simulation_rate, dt)):
            raise ValueError('Invalid simulation rate or timestep')
        self._controller = controller  # ownership transferred; do not call externally
        self._period = dt / simulation_rate
        self._commands = queue.Queue()
        self._lock = threading.Lock()
        self._snapshot = dict(controller.get_state(), busy=False)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def command(self, name):
        if name not in ('start_mission', 'pause', 'resume', 'abort', 'replan'):
            raise ValueError('Unknown command')
        if self._stop.is_set() or not self._thread.is_alive():
            raise RuntimeError('Worker closed')
        self._commands.put(name)

    def get_state(self):
        with self._lock:
            return dict(self._snapshot)

    def _publish(self, busy=False):
        state = dict(self._controller.get_state(), busy=busy)
        with self._lock:
            self._snapshot = state

    def _call(self, name):
        self._publish(busy=True)
        getattr(self._controller, name)()
        self._publish()

    def _run(self):
        try:
            while not self._stop.is_set():
                try:
                    name = self._commands.get_nowait()
                except queue.Empty:
                    name = None
                if name is not None:
                    self._call(name)
                    continue
                if self._controller.get_state()['status'] == 'RUNNING':
                    start = time.monotonic()
                    self._call('step')
                    self._stop.wait(max(0.0, self._period - (time.monotonic()-start)))
                else:
                    self._stop.wait(0.01)
        except Exception as exc:
            with self._lock:
                self._snapshot = dict(self._snapshot, status='FAILED', reason=str(exc), busy=False)
        finally:
            self._stop.set()

    def close(self, timeout=0.2):
        self._stop.set()
        self._thread.join(timeout)
        return not self._thread.is_alive()


def wait_for(worker, predicate, timeout=5):
    end = time.monotonic()+timeout
    while time.monotonic()<end:
        state = worker.get_state()
        if predicate(state): return state
        time.sleep(0.005)
    raise AssertionError(worker.get_state())


def run_tests():
    # Deterministic fake controller isolates communication from numerical physics.
    entered, release = threading.Event(), threading.Event()
    class Fake:
        def __init__(self): self.status='IDLE'; self.t=0
        def get_state(self): return dict(status=self.status,time_s=self.t)
        def start_mission(self):
            entered.set()
            if not release.wait(5): raise RuntimeError('Test timeout')
            self.status='RUNNING'
        def step(self): self.t+=0.1
        def pause(self): self.status='PAUSED'
        def resume(self): self.status='RUNNING'
        def abort(self): self.status='ABORTED'
    w=VesselWorker(Fake())
    try:
        w.command('start_mission'); assert entered.wait(2)
        assert w.get_state()['busy'] and w.get_state()['time_s']==0
        print('Telemetry accessible during blocked planning: PASSED')
        w.command('pause'); release.set()
        before=wait_for(w,lambda s:s['status']=='PAUSED' and not s['busy'])
        time.sleep(0.05); assert w.get_state()==before
        print('Queued pause and frozen state: PASSED')
        w.command('resume'); wait_for(w,lambda s:s['time_s']>0)
        print('Resume and incremental execution: PASSED')
        w.command('abort'); wait_for(w,lambda s:s['status']=='ABORTED' and not s['busy'])
        print('Abort: PASSED')
    finally:
        release.set(); assert w.close(2)
    print('Worker shutdown: PASSED')
    print('ALL WORKER TESTS PASSED')

if __name__=='__main__': run_tests()
