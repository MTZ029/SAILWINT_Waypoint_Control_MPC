"""Energy-aware activation protection tests. Simulation only."""

from dataclasses import replace
from async_mpc_supervisor import AsyncMPCSupervisor
from async_planning_pipeline import run_pipeline
from async_optimization_worker import WindSnapshot
from energy_aware_acceptance import EnergyAcceptancePolicy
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

    passed = 0

    def check(name, condition):
        nonlocal passed
        assert condition, name
        passed += 1
        print(name + ": PASSED", flush=True)

    for scenario in (
        "NOMINAL",
        "FORECAST_CHANGE",
        "STATE_MISMATCH",
        "MISSION_TERMINATION",
    ):

        print("\n" + "=" * 65)
        print("SCENARIO:", scenario)

        wind = WindSnapshot()
        active = make_active(wind)

        supervisor = AsyncMPCSupervisor(
            Worker(),
            300.,
            latency=5.,
            speeds=(1.,),
            detour_fraction=0.,
            energy_policy=EnergyAcceptancePolicy(0.),
        )

        before = signature(active)

        supervisor.tick(active, wind, 1)

        due = supervisor.pending[2]

        supervisor.tick(active, wind, 1)

        row = supervisor.energy_history[0]

        check(
            "Worker approved candidate",
            row["accepted"]
        )

        check(
            "Candidate awaiting activation",
            supervisor.candidate is not None
            and not row["activated"]
        )

        check(
            "Approval does not mutate navigation",
            signature(active) == before
        )

        while active.vessel.time < due - 1e-9:

            active.step(
                wind,
                min(.1, due - active.vessel.time)
            )

        if scenario == "FORECAST_CHANGE":

            wind = replace(
                wind,
                direction=90.
            )

        elif scenario == "STATE_MISMATCH":

            active.vessel.state = replace(
                active.vessel.state,
                x=active.vessel.state.x + 5.
            )

        elif scenario == "MISSION_TERMINATION":

            active.status = "SUCCESS"

        before_activation = signature(active)

        supervisor.tick(active, wind, 1)

        expected = scenario == "NOMINAL"

        check(
            "Correct activation outcome",
            row["activated"] == expected
        )

        check(
            "Candidate cleared",
            supervisor.candidate is None
        )

        if expected:

            check(
                "Successful activation recorded",
                row["activation_status"] == "ACCEPTED"
            )

        else:

            check(
                "Rejected activation preserves state",
                signature(active) == before_activation
            )

        print(row, flush=True)

    print("\n" + "=" * 65)
    print(f"TOTAL CHECKS PASSED: {passed} / 24")
    print("ALL ACTIVATION PROTECTION TESTS PASSED")


if __name__ == "__main__":
    main()
