from async_mpc_supervisor import AsyncMPCSupervisor
from async_planning_pipeline import run_pipeline
from energy_aware_acceptance import EnergyAcceptancePolicy
from async_optimization_worker import WindSnapshot
from test_future_state_predictor import make_active
from safe_route_switching import signature

class Worker:
    def submit(self, job):
        self.result = run_pipeline(job)
    def poll(self):
        result = self.result
        self.result = None
        return result

def main():
    wind = WindSnapshot()
    for threshold in (None, .05, 0.):
        active = make_active(wind)
        before = signature(active)
        supervisor = AsyncMPCSupervisor(Worker(), 300., latency=5.,
            speeds=(1.,), detour_fraction=0.,
            energy_policy=None if threshold is None else EnergyAcceptancePolicy(threshold))
        supervisor.tick(active, wind, 1)
        due = supervisor.pending[2]
        supervisor.tick(active, wind, 1)
        assert signature(active) == before
        if threshold is None:
            assert not supervisor.energy_history
        else:
            row = supervisor.energy_history[0]
            assert row['accepted'] == (threshold == 0.)
            assert not row['activated']
            if threshold == .05:
                assert row['activation_status'] == 'REJECTED'
            else:
                assert row['activation_status'] == 'READY'
                while active.vessel.time < due - 1e-9:
                    active.step(wind, min(.1, due-active.vessel.time))
                supervisor.tick(active, wind, 1)
                assert row['activated'] and row['activation_status'] == 'ACCEPTED', row
            print(row)
        print('Threshold', threshold, 'PASSED')
    print('ALL ENERGY SUPERVISOR DIAGNOSTIC TESTS PASSED')

if __name__ == '__main__':
    main()
