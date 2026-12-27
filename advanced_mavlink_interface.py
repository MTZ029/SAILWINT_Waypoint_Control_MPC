"""Import-safe foundation for the advanced simulation communication entry point."""
import argparse
import multiprocessing as mp
import os

NAV_MODE = 'ADVANCED_MPC'


def spawn_probe(connection):
    try:
        connection.send({'pid': os.getpid(), 'mode': NAV_MODE,
                         'module': __name__, 'process': mp.current_process().name})
    finally:
        connection.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Validate entry point without opening sockets')
    args = parser.parse_args(argv)
    if not args.check:
        parser.error('Communication is not implemented yet; use --check')
    print(f'MAIN | PID={os.getpid()} | MODE={NAV_MODE}', flush=True)
    return 0


if __name__ == '__main__':
    mp.freeze_support()
    raise SystemExit(main())
