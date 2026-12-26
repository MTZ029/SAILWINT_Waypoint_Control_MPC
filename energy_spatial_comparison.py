"""Simulation-only paired spatial benchmark for Methods D and E."""
import argparse
import math
from collections import Counter
from datetime import datetime
from multiprocessing import freeze_support
from pathlib import Path
from dataclasses import replace
from time import perf_counter
from statistics import mean

from async_spatial_regression import (
    forecast, save, create_pipeline, TARGETS, DEADLINE,
    CoupledVessel, optimize_trim, TransitionAwareRoutePlanner,
    HybridSegmentEvaluator, ActiveNavigation, Leg,
    WorkerTimeoutParameters, execute_navigation,
)
from energy_aware_acceptance import EnergyAcceptancePolicy


def common_plan(scenario):
    trim = optimize_trim(0, 1, 5+3*math.exp(-(30/35)**2),
                         270, initial_soc=80)
    if trim is None:
        raise RuntimeError("Initial trim unavailable")
    initial = replace(trim["state"], x=0., y=0.)
    vessel = CoupledVessel(initial, initial_soc=80)
    planner = TransitionAwareRoutePlanner(
        HybridSegmentEvaluator(forecast(scenario, 0), samples=2, horizon=30),
        speeds=(.5, 1., 2.), beam_width=3, detour_fraction=.25)
    start = perf_counter()
    plan = planner.solve(vessel, TARGETS, DEADLINE-10)
    elapsed = perf_counter()-start
    if not plan:
        raise RuntimeError("No common feasible initial plan")
    legs = tuple(Leg(tuple(s["start"]), tuple(s["end"]), s["speed"],
                     s["mandatory_arrival"]) for s in plan["segments"])
    assert tuple(l.end for l in legs if l.mandatory) == TARGETS
    return initial, legs, plan["energy_wh"], elapsed


def run(scenario, method, threshold, common, root):
    initial, legs, predicted_wh, initial_s = common
    vessel = CoupledVessel(initial, initial_soc=80)
    battery = vessel.battery
    active = ActiveNavigation(vessel, legs)
    out = root / scenario / method
    out.mkdir(parents=True, exist_ok=False)
    policy = None if method == "D" else EnergyAcceptancePolicy(threshold)
    params = WorkerTimeoutParameters(hard_timeout_s=40.,
                 retry_delay_s=2., maximum_consecutive_recoveries=3)
    print(f"Starting {scenario} / {method}", flush=True)
    with create_pipeline(True, params) as worker:
        result = execute_navigation(
            active, lambda x,y,t: forecast(scenario,t)(x,y,t),
            worker, DEADLINE, interval=30., latency=15.,
            adaptive_latency=True, forecast_at=lambda t: forecast(scenario,t),
            speeds=(.5,1.,2.), beam_width=3, detour_fraction=.25,
            samples=2, horizon=30., reserve=10., energy_policy=policy)
        tick = perf_counter()
    shutdown = perf_counter()-tick
    for key in ("steps","events","arrivals","worker_events",
                "latency_history","energy_history"):
        save(out/(key+".csv"), result[key])
    for key in ("worker_summary","latency_estimator","battery"):
        save(out/(key+".csv"), [result[key]])
    steps = result["steps"]
    events = result["events"]
    history = result["energy_history"]
    b = result["battery"]
    ws = result["worker_summary"]
    lh = result["latency_history"]
    included = [h for h in lh if h["included"]]
    counts = Counter(e["status"] for e in events)
    accepted = {e["request_id"] for e in events if e["status"]=="ACCEPTED"}
    activated = {h["request_id"] for h in history if h["activated"]}
    valid = [h for h in history if h["identity_valid"] and
             h["revision_valid"] and h["timing_valid"]]
    row = dict(scenario=scenario, method=method,
        threshold_wh=threshold if method=="E" else None,
        status=result["status"], reason=result["reason"],
        time_s=result["time_s"], net_wh=result["net_wh"],
        battery_gain_wh=-result["net_wh"], soc_percent=b["soc_percent"],
        arrivals=len(result["arrivals"]),
        max_arrival_error_m=max((a["error_m"] for a in result["arrivals"]),default=None),
        initial_solve_s=initial_s, initial_predicted_wh=predicted_wh,
        submitted=counts["SUBMITTED"], ready=counts["READY"],
        accepted=counts["ACCEPTED"], rejected=counts["REJECTED"],
        energy_comparisons=len(history), valid_energy_comparisons=len(valid),
        energy_approvals=sum(h["accepted"] for h in valid),
        energy_rejections=sum(not h["accepted"] for h in valid),
        mission_risks=counts["MISSION_RISK"],
        worker_failures=ws["total_failures"],
        worker_timeouts=ws["total_timeouts"],
        planning_steps=sum(s["supervisor_state"]=="PLANNING" and s["dt"]>0 for s in steps),
        max_compute_s=max(s["compute_seconds"] for s in steps),
        max_lateness_s=max(s["start_lateness_seconds"] for s in steps),
        overruns=sum(s["compute_seconds"]>.1 for s in steps),
        step_budget_misses=sum(s["start_lateness_seconds"]+s["compute_seconds"]>s["dt"]+1e-9 for s in steps if s["dt"]>0),
        degraded_seconds=sum(s["dt"] for s in steps if s["supervisor_state"]=="DEGRADED"),
        latency_observations=len(included),
        mean_latency_s=mean(h["measured_latency_s"] for h in included) if included else None,
        horizon_misses=sum(h["measured_latency_s"]>h["used_horizon_s"] for h in included),
        wall_s=result["wall_seconds"], shutdown_s=shutdown,
        balance_error_wh=b["energy_balance_error_wh"])
    checks = dict(
        mission=result["status"]=="SUCCESS",
        waypoints=tuple(active.arrivals)==TARGETS and len(result["arrivals"])==len(TARGETS) and all(a["error_m"]<=2 for a in result["arrivals"]),
        deadline=result["time_s"]<=DEADLINE+1e-7,
        battery=abs(b["energy_balance_error_wh"])<1e-7 and 0<=b["soc_percent"]<=100 and math.isclose(result["net_wh"],800-b["remaining_energy_wh"],abs_tol=1e-7),
        identity=active.vessel is vessel and vessel.battery is battery,
        concurrency=row["planning_steps"]>0,
        steps=all(0<=s["dt"]<=.1+1e-8 for s in steps),
        pacing=result["wall_seconds"]>=result["simulation_seconds"]-.15,
        worker_health=ws["total_failures"]==0 and ws["fatal_error"] is None and not ws["recovery_exhausted"],
        completed_planning=ws["total_completions"]>0,
        no_recovery=not any(e["status"]=="RECOVERY_STARTED" for e in result["worker_events"]),
        no_degraded=row["degraded_seconds"]==0,
        latency_learning=len(included)>0 and result["latency_estimator"]["observations"]==len(included),
        bounded_horizons=all(3.-1e-8<=h["used_horizon_s"]<=25.+1e-8 and 3.-1e-8<=h["next_horizon_s"]<=25.+1e-8 for h in lh),
        latency_identity=len({h["request_id"] for h in lh})==len(lh),
        forecast_identity=all(e["forecast_revision"]==e["current_forecast_revision"] for e in events if e["status"]=="ACCEPTED"),
        no_supervisor_errors=counts["ERROR"]==0)
    if method=="D":
        checks.update(policy_disabled=not history, activation=bool(accepted))
    else:
        checks.update(
            comparisons=bool(valid),
            activation_consistency=accepted==activated,
            rejected_never_activated=all(not h["activated"] for h in history if not h["accepted"]),
            activated_valid=all(h["identity_valid"] and h["revision_valid"] and h["timing_valid"] for h in history if h["activated"]),
            approved_energy=all(h["reason"]=="FEASIBILITY_IMPROVEMENT" or (h["reason"]=="ENERGY_IMPROVEMENT" and h["improvement_wh"]>policy.numerical_tolerance_wh and h["improvement_wh"]+policy.numerical_tolerance_wh>=threshold) for h in history if h["activated"]))
    save(out/"checks.csv", [dict(check=k,passed=v) for k,v in checks.items()])
    row["checks_passed"]=sum(checks.values())
    row["checks_total"]=len(checks)
    save(out/"summary.csv",[row])
    print("SUMMARY:",row,flush=True)
    print("CHECKS:",checks,flush=True)
    return row, all(checks.values())


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--scenario",choices=("stationary_field","shifting_field","both"),default="stationary_field")
    p.add_argument("--threshold",type=float,default=.05)
    p.add_argument("--method",choices=("D","E","both"),default="both")
    a=p.parse_args()
    EnergyAcceptancePolicy(a.threshold)
    root=Path("data")/"energy_spatial_comparison"/datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    root.mkdir(parents=True,exist_ok=False)
    rows=[]
    ok=True
    for scenario in ("stationary_field","shifting_field") if a.scenario=="both" else (a.scenario,):
        common=common_plan(scenario)
        for method in ("D","E") if a.method=="both" else (a.method,):
            row,passed=run(scenario,method,a.threshold,common,root)
            rows.append(row)
            ok &= passed
            save(root/"comparison.csv",rows)
            if not passed:
                print("REVIEW REQUIRED:",root,flush=True)
                raise SystemExit(1)
    print("OUTPUT:",root,flush=True)
    print("ALL SELECTED SPATIAL COMPARISON CHECKS PASSED",flush=True)


if __name__=="__main__":
    freeze_support()
    main()
