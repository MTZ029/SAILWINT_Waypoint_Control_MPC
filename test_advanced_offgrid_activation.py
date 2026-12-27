"""E7B: genuine optimization with an off-grid absolute simulation clock."""
import math
from test_advanced_mpc_activation import fixture, physical

results = []

def check(name, condition):
    passed = bool(condition)
    results.append(passed)
    print(f"{'PASS' if passed else 'FAIL'} | {name}", flush=True)
    assert passed, name

def close(a, b):
    return math.isclose(a, b, rel_tol=0, abs_tol=1e-8)

def main():
    session, worker, wind = fixture(0.0)
    try:
        active = session.controller._active
        vessel = active.vessel
        battery = vessel.battery
        # Test-only clock offset, before the first optimization submission.
        vessel.time = 0.05
        initial = vessel.time
        check('Off-grid initial clock', close(initial, 0.05))
        session.tick()
        check('Genuine optimization submitted', worker.job is not None)
        before = physical(session)
        result = worker.calculate()
        check('Optimization preserves actual navigation', physical(session) == before)
        print('Pipeline result:', result['status'])
        print('Energy comparison:', result.get('energy_comparison'))
        check('Genuine candidate ready', result['status'] == 'READY')
        check('Positive energy improvement', result['energy_comparison']['accepted'] and result['energy_comparison']['improvement_wh'] > 0)
        due = result['activation_time']
        check('Off-grid activation timestamp', close(due, 5.05))
        session.tick()
        check('Candidate retained', session.get_state()['candidate_pending'])
        check('No premature activation', session.get_state()['route_activations'] == 0)
        # Probe the limiter without changing the actual trajectory or clock.
        original = vessel.time
        try:
            vessel.time = due - 0.05
            limited = session._integration_step(0.1)
        finally:
            vessel.time = original
        check('Boundary limiter selects 50 ms', close(limited, 0.05))
        for _ in range(100):
            if vessel.time >= due - 1e-9:
                break
            session.tick()
            assert session.status == 'RUNNING', session.get_state()
        check('Nominal ticks reach off-grid boundary', close(vessel.time, due))
        check('No activation before boundary processing', session.get_state()['route_activations'] == 0)
        session.tick()
        check('Genuine route activated', session.get_state()['route_activations'] == 1)
        check('Actual vessel preserved', active.vessel is vessel)
        check('Actual battery preserved', active.vessel.battery is battery)
        check('Guidance owns actual vessel', active.guidance.vessel is vessel)
        accepted = [e for e in session.get_diagnostics()['events'] if e['status'] == 'ACCEPTED']
        check('Activation event at scheduled time', len(accepted) == 1 and close(accepted[0]['time_s'], due))
        session.supervisor.next_plan = float('inf')
        for _ in range(3000):
            if session.status != 'RUNNING':
                break
            session.tick()
        final = session.get_state()
        check('Mission succeeds', final['status'] == 'SUCCESS')
        check('Both mandatory waypoints reached', final['reached_waypoints'] == final['mandatory_waypoints'] and len(final['reached_waypoints']) == 2)
        predicted = result['candidate_evaluation']['final_energy_wh']
        actual = final['energy_wh']
        check('Predicted and actual final energy agree', abs(predicted - actual) < 1e-7)
        check('Battery accounting balanced', abs(final['battery']['energy_balance_error_wh']) < 1e-7)
        print('Initial clock [s]:', initial)
        print('Scheduled activation [s]:', due)
        print('Absolute final time [s]:', final['time_s'])
        print('Elapsed mission time [s]:', final['time_s'] - initial)
        print('Predicted final energy [Wh]:', predicted)
        print('Actual final energy [Wh]:', actual)
        print('Energy prediction error [Wh]:', abs(predicted - actual))
    finally:
        session.close()
    print(f'CHECKS PASSED: {sum(results)} / {len(results)}')

if __name__ == '__main__':
    main()
