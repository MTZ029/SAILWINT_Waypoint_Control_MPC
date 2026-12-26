"""Simulation only. Method D with causal persistence forecasts and paced execution."""
import argparse
import csv
import math
from dataclasses import replace
from pathlib import Path
from time import perf_counter
from collections import Counter
from statistics import mean
from async_optimization_worker import WindSnapshot
from async_planning_pipeline import PlanningPipeline
from recoverable_planning_pipeline import RecoverablePlanningPipeline
from worker_timeout_policy import WorkerTimeoutParameters
from future_state_predictor import ActiveNavigation, Leg
from continuous_async_navigation_v2 import execute_navigation
from coupled_vessel_model_advanced import CoupledVessel
from steady_state_optimizer_advanced import optimize_trim
from net_energy_route_planner_advanced import TransitionAwareRoutePlanner
from net_energy_segment_advanced import HybridSegmentEvaluator
from net_energy_spatial_validation import TARGETS, DEADLINE


def forecast(scenario,t):
    return WindSnapshot(5.,270.,30. if scenario=='shifting_field' and t>=150 else -30.)


def save(path,rows):
    if not rows: return
    with path.open('w',newline='',encoding='utf-8') as f:
        fields=list(dict.fromkeys(k for row in rows for k in row))
        writer=csv.DictWriter(f,fieldnames=fields); writer.writeheader(); writer.writerows(rows)


def output_root(adaptive=False, recoverable=False):
    name = 'async_spatial_regression'

    if adaptive:
        name += '_adaptive'

    if recoverable:
        name += '_recoverable'

    return Path('data') / name


def create_pipeline(
    recoverable=False,
    timeout_parameters=None
):
    if recoverable:
        return RecoverablePlanningPipeline(
            parameters=(
                WorkerTimeoutParameters()
                if timeout_parameters is None
                else timeout_parameters
            )
        )

    return PlanningPipeline()


def run(
    scenario,
    latency,
    adaptive=False,
    recoverable=False,
    timeout_parameters=None
):
    def actual(x,y,t): return forecast(scenario,t)(x,y,t)
    initial=optimize_trim(0,1,5+3*math.exp(-(30/35)**2),270,initial_soc=80)['state']
    vessel=CoupledVessel(replace(initial,x=0,y=0),initial_soc=80)
    battery=vessel.battery
    planner=TransitionAwareRoutePlanner(HybridSegmentEvaluator(forecast(scenario,0),samples=2,horizon=30),speeds=(.5,1,2),beam_width=3,detour_fraction=.25)
    print(
        'Prediction horizon mode:',
        'ADAPTIVE' if adaptive else 'FIXED',
        flush=True
    )
    print('Initial planning:',scenario,flush=True)
    tick=perf_counter(); plan=planner.solve(vessel,TARGETS,DEADLINE-10); initial_s=perf_counter()-tick
    if not plan: raise RuntimeError('No initial feasible plan')
    legs=tuple(Leg(tuple(s['start']),tuple(s['end']),s['speed'],s['mandatory_arrival']) for s in plan['segments'])
    assert tuple(l.end for l in legs if l.mandatory)==TARGETS
    active=ActiveNavigation(vessel,legs)
    print('Starting paced mission:',scenario,'initial solve seconds:',initial_s,flush=True)
    print(
        'Planning worker:',
        'RECOVERABLE' if recoverable else 'ORIGINAL',
        flush=True
    )

    with create_pipeline(
        recoverable,
        timeout_parameters
    ) as worker:
        result=execute_navigation(active,actual,worker,DEADLINE,interval=30.,latency=latency,adaptive_latency=adaptive,forecast_at=lambda t:forecast(scenario,t),speeds=(.5,1.,2.),beam_width=3,detour_fraction=.25,samples=2,horizon=30.,reserve=10.)
        tick=perf_counter()
    shutdown=perf_counter()-tick
    out=output_root(adaptive,recoverable)/scenario; out.mkdir(parents=True,exist_ok=True)
    for key in ('steps','events','arrivals'): save(out/(key+'.csv'),result[key])
    b=result['battery']; steps=result['steps']; counts=Counter(e['status'] for e in result['events'])
    row=dict(scenario=scenario,method='D',status=result['status'],reason=result['reason'],time_s=result['time_s'],net_wh=result['net_wh'],soc_percent=b['soc_percent'],arrivals=len(result['arrivals']),max_arrival_error_m=max((a['error_m'] for a in result['arrivals']),default=None),initial_solve_s=initial_s,initial_predicted_wh=plan['energy_wh'],submitted=counts['SUBMITTED'],ready=counts['READY'],accepted=counts['ACCEPTED'],rejected=counts['REJECTED'],errors=counts['ERROR'],planning_steps=sum(s['supervisor_state']=='PLANNING' and s['dt']>0 for s in steps),max_compute_s=max((s['compute_seconds'] for s in steps),default=0),overruns=sum(s['compute_seconds']>.1 for s in steps),max_lateness_s=max((s['start_lateness_seconds'] for s in steps),default=0),wall_s=result['wall_seconds'],shutdown_s=shutdown,balance_error_wh=b['energy_balance_error_wh'],latency_s=latency)
    row['prediction_mode'] = (
        'ADAPTIVE' if adaptive else 'FIXED'
    )

    row['worker_mode'] = (
        'RECOVERABLE' if recoverable else 'ORIGINAL'
    )

    if recoverable:

        worker_events = result['worker_events']
        worker_summary = result['worker_summary']

        save(
            out/'worker_events.csv',
            worker_events
        )

        save(
            out/'worker_summary.csv',
            [worker_summary]
        )

        worker_counts = Counter(
            e['status'] for e in worker_events
        )

        recovery_durations = []
        recovery_start = None

        for event in worker_events:

            if event['status'] == 'RECOVERY_STARTED':
                recovery_start = event['wall_time_s']

            elif event['status'] == 'RECOVERY_COMPLETED':

                if recovery_start is not None:

                    recovery_durations.append(
                        event['wall_time_s']
                        - recovery_start
                    )

                recovery_start = None

            elif event['status'] == 'RECOVERY_FAILED':
                recovery_start = None

        row.update(
            worker_timeouts=(
                worker_summary['total_timeouts']
            ),
            worker_failures=(
                worker_summary['total_failures']
            ),
            worker_non_timeout_failures=(
                worker_summary['total_failures']
                - worker_summary['total_timeouts']
            ),
            worker_completions=(
                worker_summary['total_completions']
            ),
            worker_generation=(
                worker_summary['generation']
            ),
            worker_final_state=(
                worker_summary['state']
            ),
            worker_recovery_exhausted=(
                worker_summary['recovery_exhausted']
            ),
            recovery_attempts=(
                worker_counts['RECOVERY_STARTED']
            ),
            completed_pool_replacements=(
                worker_counts['RECOVERY_COMPLETED']
            ),
            recovery_failures=(
                worker_counts['RECOVERY_FAILED']
            ),
            supervisor_recoveries=(
                counts['WORKER_RECOVERED']
            ),
            mean_recovery_s=(
                mean(recovery_durations)
                if recovery_durations else None
            ),
            maximum_recovery_s=(
                max(recovery_durations)
                if recovery_durations else None
            ),
            recovering_navigation_s=sum(
                s['dt'] for s in steps
                if s['supervisor_state']=='RECOVERING'
            ),
            cooldown_navigation_s=sum(
                s['dt'] for s in steps
                if s['supervisor_state']=='COOLDOWN'
            ),
            degraded_navigation_s=sum(
                s['dt'] for s in steps
                if s['supervisor_state']=='DEGRADED'
            ),
            worker_timeout_events=(
                counts['WORKER_TIMEOUT']
            ),
            worker_error_events=(
                counts['WORKER_ERROR']
            )
        )

    history = result['latency_history']

    if adaptive:

        save(out/'latency_history.csv', history)

        estimator = result['latency_estimator']

        save(out/'latency_estimator.csv', [estimator])

        included = [
            h for h in history if h['included']
        ]

        horizons = [
            h['used_horizon_s'] for h in included
        ]

        measurements = [
            h['measured_latency_s'] for h in included
        ]

        covered = [
            h for h in included
            if h['measured_latency_s']
            <= h['used_horizon_s']
        ]

        row.update(
            latency_observations=len(included),
            excluded_latency_observations=(
                len(history)-len(included)
            ),
            mean_horizon_s=(
                mean(horizons) if horizons else None
            ),
            minimum_horizon_s=(
                min(horizons) if horizons else None
            ),
            maximum_horizon_s=(
                max(horizons) if horizons else None
            ),
            final_horizon_s=(
                estimator['prediction_horizon_seconds']
            ),
            mean_measured_latency_s=(
                mean(measurements)
                if measurements else None
            ),
            maximum_measured_latency_s=(
                max(measurements)
                if measurements else None
            ),
            latency_coverage_percent=(
                100.*len(covered)/len(included)
                if included else None
            ),
            cumulative_early_wait_s=sum(
                max(
                    0.,
                    h['used_horizon_s']
                    - h['measured_latency_s']
                )
                for h in included
            ),
            horizon_misses=(
                len(included)-len(covered)
            ),
            upper_bound_limited_observations=sum(
                h['upper_bound_limited']
                for h in included
            )
        )

    else:

        row['mean_horizon_s'] = latency
        row['minimum_horizon_s'] = latency
        row['maximum_horizon_s'] = latency
        row['final_horizon_s'] = latency

    save(out/'summary.csv',[row])
    print(row,flush=True)
    checks=dict(mission=result['status']=='SUCCESS',waypoints=tuple(active.arrivals)==TARGETS and len(result['arrivals'])==len(TARGETS) and all(a['error_m']<=2 for a in result['arrivals']),deadline=result['time_s']<=DEADLINE+1e-7,battery=abs(b['energy_balance_error_wh'])<1e-7 and 0<=b['soc_percent']<=100 and math.isclose(result['net_wh'],800-b['remaining_energy_wh'],abs_tol=1e-7),identity=active.vessel is vessel and vessel.battery is battery,activation=counts['ACCEPTED']>=1,concurrency=row['planning_steps']>0,steps=all(0<=s['dt']<=.1+1e-8 for s in steps),pacing=result['wall_seconds']>=result['simulation_seconds']-.15,errors=counts['ERROR']==0)
    if adaptive:

        checks.update(
            latency_learning=(
                len(included)>0
                and estimator['observations']==len(included)
            ),
            bounded_horizons=all(
                3.-1e-8 <= h['used_horizon_s'] <= 25.+1e-8
                and
                3.-1e-8 <= h['next_horizon_s'] <= 25.+1e-8
                for h in history
            ),
            latency_diagnostics=(
                len(history)>0
                and len({
                    h['request_id'] for h in history
                })==len(history)
            ),
            forecast_activation_identity=all(
                e['forecast_revision']
                == e['current_forecast_revision']
                for e in result['events']
                if e['status']=='ACCEPTED'
            )
        )

    if recoverable:

        checks.update(
            worker_diagnostics=(
                worker_summary is not None
                and len(worker_events)>0
            ),
            worker_nominal_health=(
                worker_summary['total_failures']==0
                and worker_summary['fatal_error'] is None
                and not worker_summary['recovery_exhausted']
            ),
            worker_completed_planning=(
                worker_summary['total_completions']>0
            ),
            no_unexpected_recovery=(
                worker_counts['RECOVERY_STARTED']==0
            ),
            no_degraded_navigation=(
                row['degraded_navigation_s']==0
            )
        )

    print('Checks:',checks,flush=True)
    return row,all(checks.values())


if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('--scenario',choices=['stationary_field','shifting_field','both'],default='stationary_field'); p.add_argument('--latency',type=float,default=15.); p.add_argument(
        '--adaptive',
        action='store_true',
        help='Enable adaptive MPC prediction horizons'
    )

    p.add_argument(
        '--recoverable',
        action='store_true',
        help='Enable automatic planning worker recovery'
    )

    p.add_argument(
        '--worker-timeout',
        type=float,
        default=40.
    )

    p.add_argument(
        '--worker-retry-delay',
        type=float,
        default=2.
    )

    p.add_argument(
        '--worker-max-failures',
        type=int,
        default=3
    )

    a=p.parse_args()

    try:

        timeout_parameters = WorkerTimeoutParameters(
            hard_timeout_s=a.worker_timeout,
            retry_delay_s=a.worker_retry_delay,
            maximum_consecutive_recoveries=(
                a.worker_max_failures
            )
        )

    except ValueError as exc:

        p.error(str(exc))
    if not 0<a.latency<30: p.error('latency must be between 0 and 30 seconds')
    if a.adaptive and not 3<=a.latency<=25:
        p.error(
            'Adaptive initial latency must be between '
            '3 and 25 seconds'
        )

    assert forecast('shifting_field',149.9).center==-30 and forecast('shifting_field',150).center==30
    rows=[]; passed=True
    for scenario in ('stationary_field','shifting_field') if a.scenario=='both' else (a.scenario,):
        row,ok=run(
            scenario,
            a.latency,
            adaptive=a.adaptive,
            recoverable=a.recoverable,
            timeout_parameters=timeout_parameters
        ); rows.append(row); passed &= ok
    save(output_root(a.adaptive,a.recoverable)/('comparison_'+a.scenario+'.csv'),rows)
    print('ALL ASYNC SPATIAL REGRESSION CHECKS PASSED' if passed else 'ASYNC SPATIAL REGRESSION REQUIRES REVIEW',flush=True)
    raise SystemExit(0 if passed else 1)
