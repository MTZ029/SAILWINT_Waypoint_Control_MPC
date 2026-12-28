"""Simulation-only MAVLink telemetry, owned by communication loop."""
import math
import time
from advanced_qgc_telemetry import translate_snapshot

class AdvancedTelemetryPublisher:
    def __init__(self, connection, constants, interval=0.5, clock=time.monotonic):
        if not math.isfinite(interval) or interval <= 0: raise ValueError('Invalid interval')
        self.connection=connection; self.M=constants; self.interval=interval; self.clock=clock
        self.started=clock(); self.last=None; self.identity=None; self.errors=0; self.last_error=None; self.frames=0

    def update(self, coordinator, handler, closing=False):
        now=self.clock(); status=coordinator.status
        armed=bool(handler and handler.armed and not closing)
        identity=(coordinator.generation,status,armed,closing)
        if identity==self.identity and self.last is not None and now-self.last<self.interval: return
        self.last=now; self.identity=identity
        m=self.connection.mav; M=self.M
        try:
            mode=M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (M.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
            active=status in ('RUNNING','PAUSED','STARTING') and not closing
            m.heartbeat_send(M.MAV_TYPE_SURFACE_BOAT,M.MAV_AUTOPILOT_ARDUPILOTMEGA,mode,(handler.reported_mode() if handler and hasattr(handler, 'reported_mode') and not closing else (10 if status=='RUNNING' and not closing else 4)),M.MAV_STATE_ACTIVE if active else M.MAV_STATE_STANDBY)
            if closing or coordinator.upload is None or coordinator.backend_generation!=coordinator.generation: return
            state=coordinator.get_state()
            if state.get('status')!=status or status not in ('RUNNING','PAUSED','SUCCESS','FAILED','ABORTED'): return
            t=translate_snapshot(state,coordinator.upload.config.origin)['telemetry']
            if t is None: return
            boot=int((now-self.started)*1000)%2**32
            lat=round(t['latitude']*1e7); lon=round(t['longitude']*1e7); heading=t['heading']; soc=round(t['soc'])
            moving=status=='RUNNING'; n=t.get('north_mps'); e=t.get('east_mps')
            if n is None or e is None: return
            if not moving: n=e=0.
            speed=math.hypot(n,e); course=t.get('course_deg') if moving else None
            def cm(v): return max(-32768,min(32767,round(v*100)))
            m.sys_status_send(0,0,0,0,65535,-1,soc,0,0,0,0,0,0)
            m.battery_status_send(0,0,0,32767,[65535]*10,-1,-1,-1,soc)
            # Surface simulation: zero reference altitude, not measured elevation.
            m.gps_raw_int_send(int((now-self.started)*1e6),3,lat,lon,0,65535,65535,min(65534,round(speed*100)),65535 if course is None else round(course*100)%36000,255)
            m.global_position_int_send(boot,lat,lon,0,0,cm(n),cm(e),0,round(heading*100)%36000)
            m.vfr_hud_send(float('nan'),speed,round(heading)%360,0,0.,0.)
            m.attitude_send(boot,0.,0.,math.radians((heading+180)%360-180),0.,0.,t['yaw_rate_rad_s'] if moving else 0.)
            if 'wind_north_mps' in t:
                m.wind_cov_send(int((now-self.started)*1e6),t['wind_north_mps'],t['wind_east_mps'],0.,float('nan'),float('nan'),float('nan'),float('nan'),float('nan'))
            self.frames+=1
        except Exception as exc:
            self.errors+=1; self.last_error=repr(exc)
