import math
from advanced_physical_telemetry import enrich
from advanced_qgc_telemetry import translate_snapshot
from battery_management import BidirectionalBattery
from async_optimization_worker import WindSnapshot
from copy import deepcopy

def main():
    count=0
    def check(label, condition):
        nonlocal count
        assert condition,label
        count+=1; print('PASS | '+label)
    b=BidirectionalBattery(initial_soc=80)
    s=dict(simulation_only=True,status='RUNNING',vessel=dict(x=0.,y=0.,heading=90.,u=2.,v=1.,r=0.),speed_mps=math.sqrt(5),soc_percent=80.,energy_wh=800.,battery_gain_wh=0.,time_s=0.,waypoint_index=0,waypoint_count=1,remaining_route=((1.,2.),),battery=b.get_summary(),wind_sample=WindSnapshot()(0,0,0))
    old=deepcopy(s); t=translate_snapshot(s,(54.18,12.09))['telemetry']
    check('Immutable input',s==old)
    check('North velocity',math.isclose(t['north_mps'],-1.))
    check('East velocity',math.isclose(t['east_mps'],2.))
    check('Wind from west',t['wind_from_deg']==270.)
    check('Wind travels east',math.isclose(t['wind_east_mps'],7.))
    check('Apparent wind includes sway',math.isclose(t['apparent_wind_mps'],math.sqrt(26)))
    check('Battery energy',t['battery_energy']['remaining_energy_wh']==800.)
    check('No invented electrical measurements',not any(k in t for k in ('voltage','current','rudder','power_w')))
    check('Pause reported speed',translate_snapshot(dict(s,status='PAUSED'),(54.18,12.09))['telemetry']['reported_speed_mps']==0.)
    check('Idle unavailable',translate_snapshot(dict(status='IDLE',simulation_only=True),(54.18,12.09))['telemetry'] is None)
    calm=dict(s,wind_sample=dict(wind_speed_mps=0.,wind_direction_deg=90.))
    check('Calm direction undefined',enrich(calm)['wind_from_deg'] is None)
    for key,value in [('wind_speed_mps',-1.),('wind_speed_mps',float('nan')),('wind_direction_deg',float('inf'))]:
        bad=deepcopy(s);bad['wind_sample'][key]=value
        try: enrich(bad)
        except ValueError: check('Reject '+key+str(value),True)
        else: raise AssertionError('Invalid wind accepted')
    print(f'CHECKS PASSED: {count} / {count}')
if __name__=='__main__': main()
