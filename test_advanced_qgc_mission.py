"""Simulation-only mission preparation validation."""
from dataclasses import replace
from multiprocessing import freeze_support
import math
from advanced_qgc_mission import MissionConfig, prepare_mission
from coordinate_transform import LocalCoordinateFrame
from async_optimization_worker import WindSnapshot
from advanced_mission_controller import AdvancedMissionController


def main():
    results = []
    def check(name, passed):
        results.append(bool(passed))
        print(f'{"PASS" if passed else "FAIL"} | {name}', flush=True)
        assert passed, name
    origin = (54.18, 12.09)
    frame = LocalCoordinateFrame(*origin)
    points = tuple(frame.local_to_gps(*p) for p in ((0.,15.),(10.,60.)))
    config = MissionConfig(origin, points, 300., WindSnapshot(7.,270.))
    targets = config.local_targets()
    check('North waypoint conversion', math.dist(targets[0], (0.,15.)) < 1e-6)
    check('East/north waypoint conversion', math.dist(targets[1], (10.,60.)) < 1e-6)
    for name, changes in [('Empty mission',dict(waypoints=())), ('Origin waypoint',dict(waypoints=(origin,))), ('Duplicate waypoint',dict(waypoints=(points[0],points[0]))), ('Invalid latitude',dict(origin=(90.,0.))), ('Invalid longitude',dict(waypoints=((54.,181.),))), ('Invalid SOC',dict(initial_soc=101)), ('Invalid deadline',dict(deadline_s=10)), ('Nonfinite deadline',dict(deadline_s=float('nan'))), ('Negative wind',dict(wind=WindSnapshot(-1.,270.))), ('Spatial wind not yet supported',dict(wind=WindSnapshot(7.,270.,30.)))]:
        try:
            replace(config, **changes)
        except ValueError:
            check(name+' rejected', True)
        else:
            check(name+' rejected', False)
    print('Preparing genuine optimized route...', flush=True)
    prepared = prepare_mission(config)
    check('Initial plan exists', bool(prepared.legs))
    check('Mandatory waypoint sequence preserved', tuple(l.end for l in prepared.legs if l.mandatory)==targets)
    check('Final leg mandatory', prepared.legs[-1].mandatory)
    check('Initial position preserved', (prepared.vessel.state.x,prepared.vessel.state.y)==(0.,0.))
    check('Initial clock preserved', prepared.vessel.time==0.)
    check('Initial SOC preserved', math.isclose(prepared.vessel.battery.soc,80.))
    check('Finite predicted net energy', math.isfinite(prepared.predicted_net_energy_wh))
    controller = AdvancedMissionController()
    try:
        state = controller.start(prepared.vessel, prepared.legs, config.wind, config.deadline_s)
        check('Prepared route accepted by actual controller', state['status']=='RUNNING')
        check('Correct mandatory count', state['waypoint_count']==2)
    finally:
        controller.close()
    print('Predicted net energy [Wh]:',prepared.predicted_net_energy_wh)
    print('CHECKS PASSED:',sum(results),'/',len(results))

if __name__=='__main__':
    freeze_support()
    main()
