"""Shared evaluator integration regression."""
from copy import deepcopy
from unittest.mock import patch
from async_optimization_worker import WindSnapshot, solve_request
from future_state_predictor import predicted_request
from test_future_state_predictor import make_active
from incumbent_route_evaluator import evaluate_route, evaluate_incumbent
from safe_route_switching import prepare, signature, activate


def main():
    wind = WindSnapshot()
    active = make_active(wind)
    predicted, req = predicted_request(1, active, wind, 5, 300, speeds=(1.,), detour_fraction=0.)
    result = solve_request(req)
    assert result['status'] == 'FEASIBLE', result
    before = signature(predicted)
    assert evaluate_route is evaluate_incumbent
    with patch('safe_route_switching.evaluate_route', wraps=evaluate_route) as evaluator:
        decision = prepare(predicted, predicted, req, result, wind, 1, 1)
        assert evaluator.call_count == 1
    assert decision['status'] == 'ACCEPT', decision
    assert signature(predicted) == before
    e = decision['evaluation']
    assert e['status'] == 'FEASIBLE'
    assert e['initial_energy_wh'] == predicted.vessel.battery.energy_wh
    assert e['arrivals'] == tuple(predicted.arrivals) + req.targets
    assert e['additional_unmet_demand_wh'] <= 1e-8
    assert e['final_energy_wh'] == decision['final_energy_wh']
    assert e['arrival_time'] == decision['arrival_time']
    incumbent = evaluate_route(predicted, wind, req.deadline)
    assert incumbent['status'] == 'FEASIBLE', incumbent
    assert incumbent['initial_energy_wh'] == e['initial_energy_wh']
    assert incumbent['arrivals'] == e['arrivals']
    assert signature(predicted) == before
    for status in ('ERROR', 'INFEASIBLE'):
        with patch('safe_route_switching.evaluate_route', return_value=dict(status=status, reason='Injected evaluation result')):
            rejected = prepare(predicted, predicted, req, result, wind, 1, 1)
        assert rejected['status'] == 'REJECT'
        assert rejected['evaluation']['status'] == status
        assert not activate(predicted, rejected, 1, 1)
        assert signature(predicted) == before
    a = deepcopy(predicted)
    assert activate(a, decision, 1, 1)
    while a.status == 'RUNNING' and a.vessel.time < req.deadline:
        a.step(wind)
    assert a.status == 'SUCCESS'
    assert abs(a.vessel.battery.energy_wh - e['final_energy_wh']) < 1e-7
    assert abs(a.vessel.time - e['arrival_time']) < 1e-7
    print('Incumbent:', incumbent)
    print('Candidate:', e)
    print('ALL SHARED ROUTE EVALUATOR TESTS PASSED')


if __name__ == '__main__':
    main()
