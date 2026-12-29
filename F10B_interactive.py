"""Opt-in interactive reporting wrapper. Simulation only."""
import argparse
import os
import threading
from concurrent.futures import Future
import csv
import json
import math
import subprocess
import sys
import time
import uuid
from dataclasses import asdict
from pathlib import Path
from datetime import datetime
from copy import deepcopy

ROOT = Path(__file__).resolve().parent


def dump(path, value):
    from dataclasses import is_dataclass, asdict
    from enum import Enum
    from pathlib import Path

    def json_default(obj):
        if is_dataclass(obj) and not isinstance(obj, type):
            return asdict(obj)

        if isinstance(obj, Enum):
            return obj.value

        if isinstance(obj, Path):
            return str(obj)

        raise TypeError(
            f"Unsupported JSON type: {type(obj).__name__}"
        )

    payload = json.dumps(
        value,
        indent=2,
        allow_nan=False,
        default=json_default
    )

    path = Path(path)
    temporary = path.with_suffix(path.suffix + ".tmp")

    temporary.write_text(payload, encoding="utf-8")
    temporary.replace(path)


def sample(state):
    v = state['vessel']
    return dict(time_s=state['time_s'], x=v['x'], y=v['y'], heading=v['heading'],
                u=v['u'], v=v['v'], r=v['r'], energy_wh=state['energy_wh'],
                soc=state['soc_percent'], activations=state.get('route_activations', 0),
                status=state['status'])


def run_baseline(config, initial, legs, history=()):
    from advanced_qgc_mission import WindSnapshot
    updates = iter(history)
    pending = next(updates, None)
    from advanced_mission_controller import AdvancedMissionController
    from coupled_vessel_model_advanced import CoupledVessel, VesselState
    controller = AdvancedMissionController()
    vessel = CoupledVessel(VesselState(**initial), initial_soc=config.initial_soc)
    controller.start(vessel, legs, config.wind, config.deadline_s)
    rows = [sample(controller.get_state())]
    while controller.status == 'RUNNING':
        before = rows[-1]['time_s']
        while pending is not None and pending['time_s'] <= before + 1e-8:
            controller.update_wind(WindSnapshot(**pending['wind']))
            pending = next(updates, None)
        state = controller.tick(.1)
        rows.append(sample(state))
        if controller.status == 'RUNNING' and state['time_s'] <= before:
            raise RuntimeError('Baseline did not advance')
    return rows, controller.get_state()


def report(folder):
    from advanced_qgc_mission import MissionConfig, WindSnapshot
    from future_state_predictor import Leg
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
    data = json.loads((folder/'record.json').read_text(encoding='utf-8'))
    cfg = data['config']; cfg['wind'] = WindSnapshot(**cfg['wind'])
    config = MissionConfig(**cfg)
    fixed = tuple(Leg(tuple(l['start']), tuple(l['end']), l['speed'], l['mandatory']) for l in data['legs'])
    direct = []; previous = (0., 0.)
    for target in config.local_targets():
        direct.append(Leg(previous, target, config.initial_speed_mps, True)); previous = target
    history = data.get('weather_history', [])
    runs = {'Direct': run_baseline(config, data['initial'], direct, history),
            'Fixed optimized': run_baseline(config, data['initial'], fixed, history),
            'Actual adaptive MPC': (data['rows'], data['final'])}
    summaries = []
    for name, (rows, final) in runs.items():
        with (folder/(name.replace(' ', '_')+'.csv')).open('w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
        b = final['battery']
        summaries.append(dict(method=name, status=final['status'], duration_s=final['time_s'],
            gain_wh=final['energy_wh']-rows[0]['energy_wh'], motor_wh=b['motor_energy_wh'],
            generated_wh=b['generated_energy_wh'], losses_wh=b['battery_losses_wh'],
            unmet_wh=b['unmet_demand_wh'], balance_error_wh=b['energy_balance_error_wh'],
            waypoints=final['waypoint_index'], activations=final.get('route_activations',0)))
    dump(folder/'comparison.json', summaries)
    dump(folder/'weather_history.json', dict(source=data.get('weather_source','unspecified'), initial=data.get('weather_initial'), updates=history, beyond_record='hold last wind'))
    with (folder/'comparison.csv').open('w', newline='', encoding='utf-8') as f:
        w=csv.DictWriter(f, fieldnames=list(summaries[0])); w.writeheader(); w.writerows(summaries)
    with PdfPages(folder/'mission_comparison.tmp.pdf') as pdf:
        fig=plt.figure(figsize=(11.7,8.3)); ax=fig.add_subplot(); ax.axis('off')
        ax.set_title('SAILWINT | Interactive mission comparison', fontsize=20, loc='left')
        text = f"SIMULATION ONLY | Origin {config.origin}\nWind {config.wind.speed} m/s from {config.wind.direction} deg | Deadline {config.deadline_s} s\nInitial SOC {config.initial_soc}% | {len(config.waypoints)} mandatory waypoints\n\n"
        for s in summaries:
            text += f"{s['method']}: {s['status']} | {s['duration_s']:.1f} s | gain {s['gain_wh']:.4f} Wh\n  Motor {s['motor_wh']:.4f} Wh | generated {s['generated_wh']:.4f} Wh | arrivals {s['waypoints']}\n  Route activations {s['activations']} | unmet {s['unmet_wh']:.6g} Wh\n\n"
        text += f"Weather source: {data.get('weather_source','unspecified')} | Applied updates: {len(history)}\n"
        text += 'Actual MPC: sampled dispatcher snapshots; baselines: 0.1 s numerical steps.\nPauses excluded from simulation duration. Uniform wind; replay holds last value beyond recorded history.\nNo global optimality or real-vessel safety claim. Failed baselines are not comparable.'
        ax.text(0,.91,text,va='top',fontsize=12,linespacing=1.5,transform=ax.transAxes); pdf.savefig(fig); plt.close(fig)
        for title, xkey, ykey, ylabel in [('Trajectory','x','y','North [m]'),('Battery energy','time_s','energy_wh','Energy [Wh]'),('State of charge','time_s','soc','SOC [%]'),('Heading','time_s','heading','Heading [deg]'),('Surge velocity','time_s','u','Surge [m/s]'),('Sway velocity','time_s','v','Sway [m/s]'),('Yaw rate','time_s','r','Yaw rate [rad/s]'),('Leeway','time_s','leeway','Leeway [deg]'),('Route activations','time_s','activations','Activations')]:
            fig,ax=plt.subplots(figsize=(11.7,8.3))
            for name,(rows,_) in runs.items():
                y=[math.degrees(math.atan2(r['v'],r['u'])) if ykey=='leeway' else r[ykey] for r in rows]
                ax.plot([r[xkey] for r in rows],y,label=name)
            if xkey=='x':
                targets=config.local_targets(); ax.scatter([p[0] for p in targets],[p[1] for p in targets],marker='x',label='Mandatory targets'); ax.set_aspect('equal',adjustable='datalim')
            ax.set(title=title,xlabel='East [m]' if xkey=='x' else 'Simulation time [s]',ylabel=ylabel); ax.grid(alpha=.25); ax.legend(); fig.tight_layout(); pdf.savefig(fig); plt.close(fig)
    (folder/'mission_comparison.tmp.pdf').replace(folder/'mission_comparison.pdf')
    print('REPORT READY:', folder/'mission_comparison.pdf', flush=True)
    try:
        from sailwint_desktop_reports import deliver
        deliver(folder/'mission_comparison.pdf')
    except Exception as exc:
        print('DESKTOP DELIVERY FAILED:',repr(exc),flush=True)


def interactive(argv):
    import advanced_qgc_dispatcher as dispatcher
    from advanced_qgc_adapter import AdvancedQGCAdapter
    from advanced_mavlink_interface import main
    import advanced_qgc_adapter as adapter_module
    from advanced_qgc_mission import WindSnapshot
    from F10_launch import fetch
    original_worker = adapter_module.AdvancedVesselWorker
    mode = os.environ.get('SAILWINT_WEATHER_MODE', 'Manual')
    initial_path = os.environ.get('SAILWINT_WEATHER_FILE')
    initial_meta = json.loads(Path(initial_path).read_text(encoding='utf-8')) if initial_path else None
    interval = float(os.environ.get('SAILWINT_WEATHER_INTERVAL', '300'))
    if not math.isfinite(interval) or interval < 1: raise ValueError('Invalid refresh interval')
    print(f'WEATHER MODE: {mode} | interval={interval:g}s', flush=True)
    def fetch_weather(lat, lon, index):
        if mode == 'Controlled test':
            speed, direction = ((7., 270.), (8., 250.), (6., 290.))[min(index, 2)]
            return speed, direction, dict(provider='controlled simulation', wall_time=time.time())
        return fetch(lat, lon)
    class WeatherWorker(original_worker):
        def __init__(self, *a, **kw):
            self.weather_history = []
            self.weather_lock = threading.Lock()
            super().__init__(*a, **kw)
        def _execute(self, command, args):
            if command != 'WIND': return super()._execute(command, args)
            before = self._session.controller.get_state()['time_s']
            revision = super()._execute(command, args)
            with self.weather_lock:
                self.weather_history.append(dict(time_s=before, wind=asdict(args[0]), revision=revision))
            return revision
    class RecordingAdapter(AdvancedQGCAdapter):
        def __init__(self):
            super().__init__(); self.record = None; self.jobs=[]; self.fetch_job=None; self.wind_job=None; self.next_weather=0; self.last_wind=None; self.pending_wind=None; self.weather_index=0; self.weather_log=None
        def start(self):
            p=self._prepared
            if p is None: return super().start()
            record=dict(config=asdict(p.config), initial=asdict(p.vessel.state), legs=[asdict(l) for l in p.legs], rows=[], started_wall=time.time())
            record['rows'].append(dict(time_s=0., x=p.vessel.state.x,y=p.vessel.state.y,heading=p.vessel.state.heading,u=p.vessel.state.u,v=p.vessel.state.v,r=p.vessel.state.r,energy_wh=p.vessel.battery.energy_wh,soc=p.vessel.battery.soc,activations=0,status='RUNNING'))
            record.update(weather_source=mode, weather_initial=initial_meta, weather_history=[], weather_requests=[])
            self.fetch_job=None; self.wind_job=None; self.next_weather=time.monotonic()+interval
            self.last_wind=(p.config.wind.speed,p.config.wind.direction)
            self.pending_wind=None; self.weather_index=0
            folder=ROOT/'data'/'weather_runtime'; folder.mkdir(parents=True,exist_ok=True)
            self.weather_log=folder/(uuid.uuid4().hex+'.jsonl')
            print('WEATHER LOG:', self.weather_log, flush=True)
            future=super().start(); self.record=record; return future
        def weather_event(self, event, **details):
            row=dict(event=event, wall_time=time.time(), **details)
            payload=json.dumps(row, allow_nan=False)
            self.record['weather_requests'].append(row)
            with self.weather_log.open('a', encoding='utf-8') as f:
                f.write(payload+'\n')
            print('WEATHER:', payload, flush=True)
        def refresh(self,state):
            if mode not in ('API continuous', 'Controlled test') or self.record is None or state['status'] != 'RUNNING': return
            if self.wind_job is not None:
                if not self.wind_job.done(): return
                try:
                    revision=self.wind_job.result()
                except Exception as exc:
                    self.weather_event('UPDATE_FAILED', error=repr(exc))
                else:
                    self.last_wind=self.pending_wind
                    try:
                        self.weather_event(
                            'APPLIED',
                            revision=revision.revision,
                            observed_at=revision.observed_at,
                            snapshot=asdict(revision.snapshot),
                            wind=self.last_wind
                        )
                    except Exception as exc:
                        print('WEATHER LOG FAILED:', repr(exc), flush=True)
                self.pending_wind=None
                self.wind_job=None
            if self.fetch_job is not None:
                if not self.fetch_job.done(): return
                job,self.fetch_job=self.fetch_job,None
                try:
                    speed,direction,meta=job.result()
                    self.weather_event('RESPONSE', metadata=meta, speed=speed, direction=direction, changed=(speed,direction)!=self.last_wind)
                    if (speed,direction)!=self.last_wind:
                        self.wind_job=self._worker.update_wind(WindSnapshot(speed,direction))
                        self.pending_wind=(speed,direction)
                        print('WIND UPDATE SUBMITTED:',speed,direction,flush=True)
                except Exception as exc:
                    self.weather_event('FETCH_FAILED', error=repr(exc))
                    print('WEATHER STALE: retaining last valid wind:',repr(exc),flush=True)
                return
            if time.monotonic()<self.next_weather: return
            self.next_weather=time.monotonic()+interval
            lat,lon=self.record['config']['origin']
            job=Future(); self.fetch_job=job
            self.weather_index+=1; index=self.weather_index
            self.weather_event('REQUEST', index=index, latitude=lat, longitude=lon)
            def work():
                try: job.set_result(fetch_weather(lat,lon,index))
                except Exception as exc: job.set_exception(exc)
            threading.Thread(target=work,daemon=True).start()
        def get_state(self):
            state=super().get_state()
            try:
                self.capture(state)
                self.refresh(state)
            except Exception as exc:
                print('REPORT CAPTURE ERROR:',repr(exc),flush=True); self.record=None
            return state
        def capture(self,state):
            self.jobs=[p for p in self.jobs if p.poll() is None]
            d=self.record
            if d is None or 'vessel' not in state: return
            row=sample(state)
            if row['time_s'] > d['rows'][-1]['time_s']+1e-9: d['rows'].append(row)
            if state['status'] not in ('SUCCESS','FAILED','ABORTED','CLOSED'): return
            self.record=None
            if self._worker is not None:
                with self._worker.weather_lock: d['weather_history']=deepcopy(self._worker.weather_history)
            d['final']=state; d['diagnostics']=self.get_diagnostics(); d['wall_duration_s']=time.time()-d['started_wall']
            folder=ROOT/'data'/'interactive_missions'/(datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8]); folder.mkdir(parents=True)
            dump(folder/'record.json',d)
            if state['status']=='SUCCESS':
                with (folder/'report.log').open('w',encoding='utf-8') as log:
                    self.jobs.append(subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--report',str(folder)],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT))
                print('REPORT STARTED:',folder,flush=True)
            else: print('MISSION EVIDENCE:',folder,flush=True)
    original=dispatcher.AdvancedQGCDispatcher
    class RecordingDispatcher(original):
        def __init__(self): super().__init__(factory=RecordingAdapter)
    adapter_module.AdvancedVesselWorker=WeatherWorker
    dispatcher.AdvancedQGCDispatcher=RecordingDispatcher
    try: return main(argv)
    finally:
        dispatcher.AdvancedQGCDispatcher=original
        adapter_module.AdvancedVesselWorker=original_worker

if __name__=='__main__':
    import multiprocessing
    multiprocessing.freeze_support()
    if len(sys.argv)==3 and sys.argv[1]=='--report': report(Path(sys.argv[2]))
    else: raise SystemExit(interactive(sys.argv[1:]))
