from copy import deepcopy
from math import isclose
from advanced_qgc_telemetry import translate_snapshot
from coordinate_transform import LocalCoordinateFrame
from mpc_route_visualizer import extract_predicted_route


def main():
    origin = (54.18, 12.09)
    frame = LocalCoordinateFrame(*origin)
    state = dict(simulation_only=True, status='RUNNING', vessel=dict(x=3., y=4., heading=370., r=.02), speed_mps=1.2, soc_percent=80.1, energy_wh=801., battery_gain_wh=1., time_s=5., waypoint_index=1, waypoint_count=2, remaining_route=((5., 20.), (10., 60.)), route_activations=1, optimization_pending=True)
    count = 0
    def check(name, condition):
        nonlocal count
        assert condition, name
        count += 1
        print('PASS |', name)
    original = deepcopy(state)
    out = translate_snapshot(state, origin)
    t = out['telemetry']
    check('Snapshot not mutated', state == original)
    check('Geographic position', all(isclose(a,b,abs_tol=1e-8) for a,b in zip(frame.gps_to_local(t['latitude'],t['longitude']), (3.,4.))))
    check('Heading normalized', t['heading']==10.)
    check('Running speed', t['reported_speed_mps']==1.2)
    check('SOC preserved', t['soc']==80.1)
    check('Stored energy preserved', t['energy_wh']==801.)
    check('Gain sign', t['battery_gain_wh']==1.)
    check('Consumption sign', t['net_consumption_wh']==-1.)
    check('Waypoint progress', t['waypoint_index']==1 and t['waypoint_count']==2)
    check('Optimization status', t['optimization_pending'] and t['route_activations']==1)
    check('Route starts at actual position', out['route'][0]==dict(latitude=t['latitude'],longitude=t['longitude']))
    check('Legacy visualizer compatibility', out['route']==extract_predicted_route(out['route_state'],frame))
    check('Intermediate route retained', len(out['route'])==3)
    paused=translate_snapshot(dict(state,status='PAUSED'),origin)
    check('Paused route retained', paused['route']==out['route'])
    check('Paused reported speed zero', paused['telemetry']['reported_speed_mps']==0.)
    check('Paused physical speed preserved', paused['telemetry']['velocity']==1.2)
    for status in ('SUCCESS','FAILED','ABORTED','CLOSED'):
        terminal=translate_snapshot(dict(state,status=status,waypoint_index=2),origin)
        check(status+' route cleared', terminal['route']==[] and extract_predicted_route(terminal['route_state'],frame)==[])
    check('Idle does not fabricate telemetry', translate_snapshot(dict(status='IDLE',simulation_only=True),origin)['telemetry'] is None)
    check('Preparing does not fabricate route', translate_snapshot(dict(status='PREPARING',simulation_only=True),origin)['route']==[])
    for name, bad in [('Nonfinite position',dict(state,vessel=dict(state['vessel'],x=float('nan')))),('Invalid SOC',dict(state,soc_percent=101)),('Invalid progress',dict(state,waypoint_index=3)),('Non simulation snapshot',dict(state,simulation_only=False)),('Invalid route point',dict(state,remaining_route=((float('inf'),0),))),('Incomplete success',dict(state,status='SUCCESS'))]:
        try: translate_snapshot(bad,origin)
        except ValueError: check(name+' rejected',True)
        else: check(name+' rejected',False)
    check('No fabricated rudder or wind', 'rudder' not in t and 'wind' not in t)
    print(f'CHECKS PASSED: {count} / 29')
    assert count==29

if __name__=='__main__': main()
