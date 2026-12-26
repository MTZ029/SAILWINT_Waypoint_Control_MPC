"""Simulation only: paced navigation with independent background planning."""
import math
from time import perf_counter, sleep
from async_mpc_supervisor import AsyncMPCSupervisor


def execute_navigation(active, wind, worker, deadline, interval=30., latency=15., mission_version=1, forecast_at=None, **settings):
    if not math.isfinite(deadline) or deadline <= active.vessel.time:
        raise ValueError('Invalid deadline')
    supervisor = AsyncMPCSupervisor(worker, deadline, interval=interval, latency=latency, **settings)
    targets = tuple(l.end for l in active.legs[active.index:] if l.mandatory)
    previous_arrivals = tuple(active.arrivals)
    initial_energy = active.vessel.battery.energy_wh
    initial_time = active.vessel.time
    start = perf_counter()
    steps = []; arrivals = []; last_start = None
    while active.status == 'RUNNING' and active.vessel.time < deadline-1e-9:
        due = start + active.vessel.time-initial_time
        sleep(max(0., due-perf_counter()))
        tick = perf_counter(); t = active.vessel.time
        n = len(active.arrivals)
        state = supervisor.tick(active, wind if forecast_at is None else forecast_at(t), mission_version)
        after_supervisor = perf_counter()
        # Match predictor's final fractional step exactly at activation boundary.
        boundary = deadline
        if supervisor.pending is not None:
            boundary = min(boundary, supervisor.pending[2]) if supervisor.pending[2]>t+1e-9 else boundary
        if supervisor.candidate is not None:
            a = supervisor.candidate['activation_time']
            if a>t+1e-9: boundary=min(boundary,a)
        dt = min(.1,boundary-t)
        active.step(wind,dt)
        end = perf_counter()
        for target in active.arrivals[n:]:
            arrivals.append(dict(target=target,time_s=active.vessel.time,error_m=math.dist((active.vessel.state.x,active.vessel.state.y),target)))
        steps.append(dict(time_s=t,dt=active.vessel.time-t,supervisor_state=state,supervisor_seconds=after_supervisor-tick,compute_seconds=end-tick,start_lateness_seconds=max(0.,tick-due),wall_interval_seconds=None if last_start is None else tick-last_start))
        last_start=tick
        if active.status=='RUNNING' and active.vessel.time<=t: raise RuntimeError('Navigation stalled')
    supervisor.tick(active,wind if forecast_at is None else forecast_at(active.vessel.time),mission_version)
    status=active.status if active.status!='RUNNING' else 'FAILED'
    reason=active.reason if active.status!='RUNNING' else 'Deadline reached'
    if status=='SUCCESS' and tuple(active.arrivals)!=previous_arrivals+targets:
        status,reason='FAILED','Mandatory arrival mismatch'
    return dict(status=status,reason=reason,time_s=active.vessel.time,wall_seconds=perf_counter()-start,simulation_seconds=active.vessel.time-initial_time,net_wh=initial_energy-active.vessel.battery.energy_wh,battery=active.vessel.battery.get_summary(),arrivals=arrivals,events=supervisor.events,steps=steps,
                latency_history=supervisor.latency_history,
                energy_history=supervisor.energy_history,
                worker_events=(
                    list(worker.events)
                    if supervisor.recovery_aware
                    else []
                ),
                worker_summary=(
                    worker.get_summary()
                    if supervisor.recovery_aware
                    else None
                ),
                latency_estimator=(
                    supervisor.latency_estimator.get_summary()
                    if supervisor.latency_estimator is not None
                    else None
                ))
