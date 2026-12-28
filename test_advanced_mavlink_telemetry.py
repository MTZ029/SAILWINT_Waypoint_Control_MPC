import os
os.environ['MAVLINK20']='1'
import time
from types import SimpleNamespace as NS
from pymavlink import mavutil
from advanced_mavlink_telemetry import AdvancedTelemetryPublisher
from advanced_qgc_telemetry import translate_snapshot

def main():
    M=mavutil.mavlink
    rx=mavutil.mavlink_connection('udpin:127.0.0.1:0')
    tx=mavutil.mavlink_connection('udpout:127.0.0.1:'+str(rx.port.getsockname()[1]),source_system=42,source_component=1)
    count=0
    def check(label,condition):
        nonlocal count
        assert condition,label
        count+=1;print('PASS | '+label)
    state=dict(simulation_only=True,status='RUNNING',vessel=dict(x=0.,y=0.,heading=90.,u=2.,v=1.,r=.1),speed_mps=5**.5,soc_percent=80.,energy_wh=800.,battery_gain_wh=0.,time_s=1.,waypoint_index=0,waypoint_count=1,remaining_route=((1.,2.),),wind_sample=dict(wind_speed_mps=7.,wind_direction_deg=270.))
    c=NS(status='RUNNING',generation=1,backend_generation=1,upload=NS(config=NS(origin=(54.18,12.09))),get_state=lambda:state)
    h=NS(armed=True); clock=[10.]; p=AdvancedTelemetryPublisher(tx,M,clock=lambda:clock[0])
    def receive():
        result={}; end=time.monotonic()+.5
        while time.monotonic()<end:
            msg=rx.recv_match(blocking=False)
            if msg: result[msg.get_type()]=msg
            else: time.sleep(.002)
        return result
    try:
        p.update(c,h); d=receive(); check('No encoding errors',p.errors==0)
        check('All eight genuine UDP messages',set(('HEARTBEAT','SYS_STATUS','BATTERY_STATUS','GPS_RAW_INT','GLOBAL_POSITION_INT','VFR_HUD','ATTITUDE','WIND_COV'))<=set(d))
        check('Armed heartbeat',bool(d['HEARTBEAT'].base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED))
        check('SOC',d['BATTERY_STATUS'].battery_remaining==80)
        check('Unknown current',d['BATTERY_STATUS'].current_battery==-1)
        check('Unknown voltage',d['BATTERY_STATUS'].voltages[0]==65535)
        check('Geographic velocity',d['GLOBAL_POSITION_INT'].vx==-100 and d['GLOBAL_POSITION_INT'].vy==200)
        check('Wind east',abs(d['WIND_COV'].wind_y-7)<1e-5)
        p.update(c,h);check('Rate suppression',not receive())
        c.status=state['status']='PAUSED';p.update(c,h);d=receive();check('Pause zero velocity',d['GLOBAL_POSITION_INT'].vx==d['GLOBAL_POSITION_INT'].vy==0)
        c.generation=2;p.update(c,h);d=receive();check('Replacement no stale position',set(d)=={'HEARTBEAT'})
        h.armed=False;p.update(c,h,True);d=receive();check('Shutdown disarmed',not d['HEARTBEAT'].base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
        print(f'PASSED: {count} / {count}')
    finally: tx.close();rx.close()
if __name__=='__main__':main()
