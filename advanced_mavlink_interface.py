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
    parser.add_argument('--run', action='store_true', help='Run localhost simulation')
    parser.add_argument('--port', type=int, default=14551)
    parser.add_argument('--qgc-port', type=int, default=14550)
    parser.add_argument('--route-port', type=int, default=14560)
    parser.add_argument('--diagnostics-port', type=int, default=14561)
    parser.add_argument('--latitude', type=float, default=54.18)
    parser.add_argument('--longitude', type=float, default=12.09)
    parser.add_argument('--soc', type=float, default=80.)
    parser.add_argument('--wind-speed', type=float, default=7.)
    parser.add_argument('--wind-direction', type=float, default=270.)
    parser.add_argument('--deadline', type=float, default=300.)
    args = parser.parse_args(argv)
    if args.run and not args.check:
        return run_simulation(args)
    if not args.check:
        parser.error('Explicit --run or --check required')
    print(f'MAIN | PID={os.getpid()} | MODE={NAV_MODE}', flush=True)
    return 0


def run_simulation(args):
    import time
    os.environ['MAVLINK20']='1'
    from pymavlink import mavutil
    from advanced_qgc_dispatcher import AdvancedQGCDispatcher
    from advanced_qgc_replacement import MissionReplacementCoordinator
    from advanced_mission_protocol import AdvancedMissionReceiver
    from advanced_mavlink_commands import AdvancedMAVLinkCommands
    from advanced_qgc_communication import AdvancedCommunication
    from advanced_route_publisher import AdvancedRoutePublisher
    from advanced_mavlink_telemetry import AdvancedTelemetryPublisher
    M=mavutil.mavlink
    connection=mavutil.mavlink_connection(f'udpin:127.0.0.1:{args.port}',source_system=42,source_component=1)
    from advanced_mpc_diagnostics import DiagnosticPublisher
    service=None; route=None; coordinator=None; diagnostics=None
    try:
        peer=('127.0.0.1',args.qgc_port)
        connection.clients.add(peer); connection.clients_last_alive[peer]=time.time()
        coordinator=MissionReplacementCoordinator(AdvancedQGCDispatcher())
        def settings():
            return dict(vessel_position=(args.latitude,args.longitude),initial_soc=args.soc,initial_speed_mps=1.,deadline_s=args.deadline,wind_mode='MANUAL',wind_speed=args.wind_speed,wind_direction=args.wind_direction)
        receiver=AdvancedMissionReceiver(connection,coordinator,settings,M)
        handler=AdvancedMAVLinkCommands(connection,receiver,coordinator,M)
        route=AdvancedRoutePublisher(port=args.route_port)
        diagnostics=DiagnosticPublisher(args.diagnostics_port)
        telemetry=AdvancedTelemetryPublisher(connection,M)
        service=AdvancedCommunication(connection,receiver,coordinator,command_handler=handler,route_publisher=route,telemetry_publisher=telemetry)
        print('SIMULATION ONLY | ADVANCED_MPC | localhost',flush=True)
        while not service.closed:
            service.step(); diagnostics.update(coordinator, service.closing); time.sleep(.005)
    except KeyboardInterrupt:
        pass
    finally:
        if diagnostics is not None:
            diagnostics.update(coordinator, True); diagnostics.close()
        if service is not None:
            if not service.shutdown(timeout=60.): raise RuntimeError('Shutdown incomplete')
        else:
            if route is not None: route.close()
            if coordinator is not None: coordinator.close()
            connection.close()
    return 0


if __name__ == '__main__':
    mp.freeze_support()
    raise SystemExit(main())
