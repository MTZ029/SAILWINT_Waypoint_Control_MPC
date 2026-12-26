"""Real process smoke test; approximately one minute of paced simulation."""
import csv
from pathlib import Path
from time import perf_counter
from async_planning_pipeline import PlanningPipeline
from async_optimization_worker import WindSnapshot
from test_future_state_predictor import make_active
from continuous_async_navigation import execute_navigation


def main():
    wind=WindSnapshot(); active=make_active(wind)
    vessel=active.vessel; battery=vessel.battery
    targets=tuple(l.end for l in active.legs if l.mandatory)
    with PlanningPipeline() as worker:
        result=execute_navigation(active,wind,worker,300.,interval=30.,latency=5.,speeds=(1.,),detour_fraction=0.)
        shutdown_start=perf_counter()
    shutdown_seconds=perf_counter()-shutdown_start
    out=Path('data/continuous_async_navigation'); out.mkdir(parents=True,exist_ok=True)
    for key in ('steps','events','arrivals'):
        rows=result[key]
        if rows:
            with (out/(key+'.csv')).open('w',newline='',encoding='utf-8') as f:
                writer=csv.DictWriter(f,fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    steps=result['steps']; events=result['events']
    counts={k:sum(e['status']==k for e in events) for k in ('SUBMITTED','READY','ACCEPTED','REJECTED','ERROR')}
    print('Mission:',result['status'],result['reason'],flush=True)
    print('Simulation seconds:',result['simulation_seconds'],'Wall seconds:',result['wall_seconds'],'Shutdown seconds:',shutdown_seconds)
    print('Planning events:',counts)
    print('Navigation steps:',len(steps),'While planning:',sum(s['supervisor_state']=='PLANNING' and s['dt']>0 for s in steps))
    print('Max compute seconds:',max(s['compute_seconds'] for s in steps),'Max supervisor seconds:',max(s['supervisor_seconds'] for s in steps))
    print('Compute overruns >100 ms:',sum(s['compute_seconds']>.1 for s in steps),'Max start lateness:',max(s['start_lateness_seconds'] for s in steps))
    print('Arrivals:',result['arrivals'],'Net Wh:',result['net_wh'],'Balance error:',result['battery']['energy_balance_error_wh'])
    assert result['status']=='SUCCESS',result['reason']
    assert tuple(active.arrivals)==targets
    assert all(a['error_m']<=2 for a in result['arrivals'])
    assert active.vessel is vessel and vessel.battery is battery
    assert abs(result['battery']['energy_balance_error_wh'])<1e-7
    assert result['time_s']<=300+1e-8
    assert counts['ACCEPTED']>=1,events
    assert any(s['supervisor_state']=='PLANNING' and s['dt']>0 for s in steps)
    assert all(0<=s['dt']<=.1+1e-8 for s in steps)
    assert result['wall_seconds']>=result['simulation_seconds']-.15
    print('ALL CONTINUOUS ASYNCHRONOUS NAVIGATION TESTS PASSED')

if __name__=='__main__': main()
