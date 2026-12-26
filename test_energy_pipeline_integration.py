from dataclasses import replace
from multiprocessing import freeze_support
from async_planning_pipeline import make_request, run_pipeline, PlanningPipeline
from energy_aware_acceptance import EnergyAcceptancePolicy
from async_optimization_worker import WindSnapshot
from test_future_state_predictor import make_active
from test_async_planning_pipeline import wait
from safe_route_switching import signature, activate
import os


def main():
    wind = WindSnapshot()
    active = make_active(wind)
    before = signature(active)
    job = make_request(1, 1, active, wind, 5, 300, speeds=(1.,), detour_fraction=0.)
    baseline = run_pipeline(job)
    assert baseline['status'] == 'READY', baseline
    assert 'energy_comparison' not in baseline
    enabled = replace(job, energy_policy=EnergyAcceptancePolicy())
    result = run_pipeline(enabled)
    assert result['status'] == 'REJECT', result
    assert result['energy_comparison']['reason'] == 'INSUFFICIENT_ENERGY_IMPROVEMENT', result
    assert result['incumbent_evaluation']['initial_energy_wh'] == result['candidate_evaluation']['initial_energy_wh']
    assert not activate(active, result['decision'], 1, 1)
    assert signature(active) == before == signature(job.active)
    print('Default compatibility and negligible improvement rejection: PASSED')
    zero = run_pipeline(replace(enabled, energy_policy=EnergyAcceptancePolicy(0.)))
    assert zero['status'] == 'READY', zero
    assert zero['energy_comparison']['accepted']
    print('Configurable threshold: PASSED')
    with PlanningPipeline() as worker:
        worker.submit(enabled)
        remote, _, _ = wait(worker)
        assert remote['pid'] != os.getpid()
        assert remote['status'] == 'REJECT', remote
        assert remote['energy_comparison'] == result['energy_comparison']
        assert signature(active) == before
    print('Independent process and state isolation: PASSED')
    print(result['energy_comparison'])
    print('ALL ENERGY PIPELINE INTEGRATION TESTS PASSED')

if __name__ == '__main__':
    freeze_support()
    main()
