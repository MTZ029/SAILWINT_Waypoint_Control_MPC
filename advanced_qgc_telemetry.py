"""Pure simulation snapshot translation; no transport or resource ownership."""
import math
from coordinate_transform import LocalCoordinateFrame

ACTIVE = ('RUNNING', 'PAUSED')
TERMINAL = ('SUCCESS', 'FAILED', 'ABORTED', 'CLOSED')


def finite(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('Nonfinite telemetry')
    return value


def point(value):
    x, y = value
    return finite(x), finite(y)


def geographic(frame, xy):
    lat, lon = point(frame.local_to_gps(*xy))
    if not -90 <= lat <= 90 or not -180 <= lon <= 180:
        raise ValueError('Invalid geographic position')
    return dict(latitude=lat, longitude=lon)


def translate_snapshot(state, origin):
    """Return telemetry, legacy route state and geographic route from one snapshot.

    None physical telemetry means no new vessel measurement; retain last position.
    Rudder and wind are intentionally not fabricated from unavailable fields.
    """
    if state.get('simulation_only') is not True:
        raise ValueError('Expected simulation-only snapshot')
    status = state['status']
    result = dict(status=status, reason=state.get('reason', ''),
                  simulation_only=True, telemetry=None, route_state=None, route=[])
    if 'vessel' not in state:
        if status in ACTIVE:
            raise ValueError('Active snapshot missing vessel')
        return result
    frame = LocalCoordinateFrame(*origin)
    vessel = state['vessel']
    xy = point((vessel['x'], vessel['y']))
    speed = finite(state['speed_mps'])
    soc = finite(state['soc_percent'])
    time_s = finite(state['time_s'])
    energy = finite(state['energy_wh'])
    gain = finite(state['battery_gain_wh'])
    if speed < 0 or not 0 <= soc <= 100 or time_s < 0 or energy < 0:
        raise ValueError('Invalid physical telemetry')
    reached, count = state['waypoint_index'], state['waypoint_count']
    if type(reached) is not int or type(count) is not int or not 0 <= reached <= count:
        raise ValueError('Invalid waypoint progress')
    if status == 'SUCCESS' and reached != count:
        raise ValueError('Incomplete successful mission')
    targets = tuple(point(p) for p in state['remaining_route']) if status in ACTIVE else ()
    result['telemetry'] = dict(**geographic(frame, xy), position=xy,
        heading=finite(vessel['heading']) % 360, velocity=speed,
        reported_speed_mps=speed if status == 'RUNNING' else 0.,
        yaw_rate_rad_s=finite(vessel['r']), soc=soc, energy_wh=energy,
        battery_gain_wh=gain, net_consumption_wh=-gain, time_s=time_s,
        waypoint_index=reached, waypoint_count=count,
        optimization_pending=bool(state.get('optimization_pending', False)),
        candidate_pending=bool(state.get('candidate_pending', False)),
        route_activations=state.get('route_activations', 0),
        forecast_revision=state.get('forecast_revision'))
    from advanced_physical_telemetry import enrich
    result['telemetry'].update(enrich(state))
    result['route_state'] = dict(status=status, position=xy, targets=targets,
                                 time_s=time_s)
    if targets:
        result['route'] = [geographic(frame, p) for p in (xy, *targets)]
    return result
