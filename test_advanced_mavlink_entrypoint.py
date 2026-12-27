import multiprocessing as mp
import os
import subprocess
import sys
import threading
import psutil


def main():
    checks = []
    def check(name, passed):
        checks.append(bool(passed))
        print(('PASS' if passed else 'FAIL') + ' | ' + name, flush=True)
    process = psutil.Process()
    def snapshot():
        return (set(t.ident for t in threading.enumerate()),
                set((p.pid,p.create_time()) for p in process.children(recursive=True)),
                set((str(c.laddr),str(c.raddr),c.status) for c in process.net_connections(kind='inet')))
    before = snapshot()
    import advanced_mavlink_interface as entry
    check('Import has no persistent resource side effects', before == snapshot())
    check('Advanced mode selected', entry.NAV_MODE == 'ADVANCED_MPC')
    result = subprocess.run([sys.executable, entry.__file__, '--check'], capture_output=True, text=True, timeout=15)
    check('Guarded main executes exactly once', result.returncode == 0 and result.stdout.count('MAIN |') == 1)
    result = subprocess.run([sys.executable, entry.__file__], capture_output=True, text=True, timeout=15)
    check('Unimplemented communication fails closed', result.returncode != 0 and 'Communication is not implemented' in result.stderr)
    ctx = mp.get_context('spawn')
    receiver, sender = ctx.Pipe(duplex=False)
    child = ctx.Process(target=entry.spawn_probe, args=(sender,))
    try:
        child.start()
        sender.close()
        available = receiver.poll(15)
        check('Spawned child responds', available)
        data = receiver.recv() if available else {}
        print('CHILD:', data, flush=True)
        check('Child has independent PID', data.get('pid') == child.pid and child.pid != os.getpid())
        check('Child imports entry point as module', data.get('module') == 'advanced_mavlink_interface')
        check('Child preserves advanced mode', data.get('mode') == entry.NAV_MODE)
        child.join(5)
        check('Child exits successfully', child.exitcode == 0)
    finally:
        receiver.close()
        sender.close()
        if child.pid is not None:
            if child.is_alive():
                child.terminate()
                child.join(5)
            child.close()
    check('No active multiprocessing children', not mp.active_children())
    check('No new network connections', before[2] == snapshot()[2])
    print(f'CHECKS PASSED: {sum(checks)} / {len(checks)}', flush=True)
    return 0 if all(checks) else 1


if __name__ == '__main__':
    mp.freeze_support()
    raise SystemExit(main())
