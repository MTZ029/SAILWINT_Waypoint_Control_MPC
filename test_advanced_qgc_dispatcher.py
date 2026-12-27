import threading
import time
from advanced_qgc_dispatcher import AdvancedQGCDispatcher


def main():
    entered, release = threading.Event(), threading.Event()
    owners = []
    class Fake:
        def __init__(self):
            self.status = 'IDLE'
            self.attempts = 0
        def get_state(self):
            owners.append(threading.get_ident())
            return {'status': self.status, 'simulation_only': True}
        def get_diagnostics(self): return {}
        def retire(self):
            entered.set()
            if not release.wait(5): raise RuntimeError('test gate timeout')
            return True
        def poll(self): raise ValueError('injected failure')
        def close(self):
            self.attempts += 1
            if self.attempts == 1: return False
            self.status = 'CLOSED'
            return True
    d = AdvancedQGCDispatcher(Fake)
    count = 0
    def check(label, condition):
        nonlocal count
        assert condition, label
        count += 1
        print('PASS |', label)
    def collect():
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            result = d.collect()
            if result is not None: return result
            time.sleep(.005)
        raise TimeoutError('dispatcher test')
    def rejected(name):
        try: d.submit(name)
        except RuntimeError: return True
        return False
    try:
        d.submit('retire')
        check('Retirement runs in background', entered.wait(2))
        check('Pending operation visible', d.busy)
        check('Collection does not wait', d.collect() is None)
        check('Overlapping operation rejected', rejected('poll'))
        check('Snapshot readable during retirement', d.get_state()['status']=='IDLE')
        release.set()
        check('Retirement result delivered', collect()==('retire',True,None))
        d.submit('poll')
        check('Exception delivered', 'injected failure' in collect()[2])
        d.submit('close')
        check('Incomplete close reported', collect()==('close',False,None))
        check('New work rejected during shutdown', rejected('poll'))
        d.submit('close')
        check('Close retry succeeds', collect()==('close',True,None))
        check('Closed snapshot', d.get_state()['status']=='CLOSED')
        check('Closed dispatcher rejects work', rejected('close'))
        check('Single background owner', len(set(owners))==1 and owners[0]!=threading.get_ident())
    finally:
        release.set()
        # Test-only emergency executor cleanup.
        d._pool.shutdown(wait=True)
    print(f'CHECKS PASSED: {count} / 13')

if __name__ == '__main__': main()
