import time
import threading
from advanced_qgc_preparation import PreparationCoordinator
from advanced_qgc_mission_bridge import convert_upload
from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_adapter import AdvancedQGCAdapter

count = 0
def check(name, value):
    global count
    assert value, name
    count += 1
    print('PASS |', name)

def wait(predicate, timeout=180):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate(): return
        time.sleep(.01)
    raise TimeoutError('Wait expired')

def main():
    upload = convert_upload([(54.18,12.09),(54.180135,12.09),(54.18054,12.09015)], vessel_position=(54.18,12.09), initial_soc=80, initial_speed_mps=1, deadline_s=300, wind_mode='MANUAL', wind_speed=7, wind_direction=270)
    for fail in (False, True):
        gate = threading.Event()
        entered = threading.Event()
        def prepare(config):
            entered.set()
            if not gate.wait(30): raise TimeoutError('Test gate')
            if fail: raise ValueError('Injected preparation failure')
            from advanced_qgc_mission import prepare_mission
            return prepare_mission(config)
        d = AdvancedQGCDispatcher(lambda: AdvancedQGCAdapter(prepare=prepare))
        c = PreparationCoordinator(d)
        try:
            check('Initial idle', c.status == 'IDLE')
            c.begin(upload)
            check('Preparation submitted', c.status == 'PREPARING')
            wait(lambda: entered.is_set())
            check('Preparation worker entered', entered.is_set())
            try: c.begin(upload)
            except RuntimeError: rejected = True
            else: rejected = False
            check('Overlapping upload rejected', rejected)
            start = time.monotonic()
            for _ in range(50):
                c.tick()
                time.sleep(.01)
            elapsed = time.monotonic()-start
            print('50 gated loop iterations:', elapsed)
            check('Loop responsive while preparation blocked', elapsed < 2)
            check('No premature ready', c.status == 'PREPARING')
            gate.set()
            wait(lambda: c.tick() in ('READY','FAILED'))
            check('Expected terminal preparation status', c.status == ('FAILED' if fail else 'READY'))
            check('Failure reason preserved' if fail else 'Upload retained', 'Injected preparation failure' in (c.error or '') if fail else c.upload == upload)
        finally:
            gate.set()
            def drain():
                d.collect()
                return not d.busy
            wait(drain)
            d.submit('close', 180)
            wait(drain)
            check('Dispatcher closed', d.get_state()['status'] == 'CLOSED')
    print(f'CHECKS PASSED: {count} / 18')

if __name__ == '__main__':
    main()
