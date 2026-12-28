"""Physical telemetry enrichment; simulation only, no transport ownership."""
import math

def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("Invalid physical measurement")
    return float(value)

def enrich(state):
    result = {}
    vessel = state['vessel']
    if 'u' in vessel and 'v' in vessel:
        u, v = number(vessel['u']), number(vessel['v'])
        h = math.radians(number(vessel['heading']))
        n, e = u*math.cos(h)-v*math.sin(h), u*math.sin(h)+v*math.cos(h)
        result.update(surge_mps=u, sway_mps=v, north_mps=n, east_mps=e,
                      course_deg=math.degrees(math.atan2(e,n))%360 if math.hypot(n,e)>1e-9 else None)
    if 'battery' in state:
        b = state['battery']
        keys = ('initial_energy_wh','remaining_energy_wh','generated_energy_wh','requested_load_energy_wh',
                'served_load_energy_wh','motor_energy_wh','auxiliary_energy_wh','charged_energy_wh',
                'discharged_energy_wh','unused_generation_wh','unmet_demand_wh','battery_losses_wh')
        energy = {k:number(b[k]) for k in keys}
        if any(x<0 for x in energy.values()): raise ValueError('Negative cumulative energy')
        if not math.isclose(energy['remaining_energy_wh'],number(state['energy_wh']),abs_tol=1e-8):
            raise ValueError('Battery snapshot inconsistent')
        result['battery_energy'] = energy
    if 'wind_sample' in state:
        w=state['wind_sample']; speed=number(w['wind_speed_mps']); direction=number(w['wind_direction_deg'])%360
        if speed<0: raise ValueError('Negative wind speed')
        a=math.radians(direction); n,e=-speed*math.cos(a),-speed*math.sin(a)
        result.update(wind_speed_mps=speed,wind_from_deg=direction if speed>1e-9 else None,
                      wind_north_mps=n,wind_east_mps=e)
        if 'north_mps' in result:
            an,ae=n-result['north_mps'],e-result['east_mps']; magnitude=math.hypot(an,ae)
            result.update(apparent_wind_mps=magnitude,apparent_wind_from_deg=math.degrees(math.atan2(-ae,-an))%360 if magnitude>1e-9 else None)
    return result
