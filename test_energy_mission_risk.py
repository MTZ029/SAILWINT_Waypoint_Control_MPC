"""Deterministic mission-risk integration tests. Simulation only."""

from unittest.mock import patch
from async_optimization_worker import WindSnapshot
from async_planning_pipeline import make_request, run_pipeline
from async_mpc_supervisor import AsyncMPCSupervisor
from energy_aware_acceptance import EnergyAcceptancePolicy
from test_future_state_predictor import make_active
from safe_route_switching import signature


def main():
    passed = 0

    def check(name, condition):
        nonlocal passed
        assert condition, name
        passed += 1
        print(name + ": PASSED", flush=True)

    wind = WindSnapshot()

    for expected in ("FEASIBLE", "INFEASIBLE", "ERROR"):
        print("\n" + "=" * 65)
        print("INCUMBENT:", expected)

        active = make_active(wind)
        before = signature(active)

        deadline = 300. if expected != "INFEASIBLE" else 30.

        job = make_request(
            1, 1, active, wind, 5., deadline,
            energy_policy=EnergyAcceptancePolicy(.05),
            speeds=(1.,),
            detour_fraction=0.
        )

        unavailable = {"status": "INFEASIBLE"}

        with patch(
            "async_planning_pipeline.solve_request",
            return_value=unavailable
        ):
            if expected == "ERROR":
                with patch(
                    "async_planning_pipeline.evaluate_route",
                    return_value={
                        "status": "ERROR",
                        "reason": "Injected evaluation error"
                    }
                ):
                    result = run_pipeline(job)
            else:
                result = run_pipeline(job)

        comparison = result["energy_comparison"]

        print(comparison)

        check(
            "Optimizer result preserved",
            result["status"] == "INFEASIBLE"
        )

        check(
            "Incumbent correctly classified",
            comparison["incumbent_status"] == expected
        )

        check(
            "Unavailable candidate identified",
            comparison["candidate_status"] == "NOT_EVALUATED"
        )

        check(
            "Unsafe activation prevented",
            not comparison["accepted"]
        )

        check(
            "Mission risk correctly classified",
            comparison["mission_risk"] == (
                expected == "INFEASIBLE"
            )
        )

        check(
            "Original navigation preserved",
            signature(active) == before
        )

        class Worker:
            def submit(self, job):
                self.result = result

            def poll(self):
                value = self.result
                self.result = None
                return value

        supervisor = AsyncMPCSupervisor(
            Worker(),
            deadline,
            latency=5.,
            energy_policy=EnergyAcceptancePolicy(.05),
            speeds=(1.,),
            detour_fraction=0.
        )

        supervisor.tick(active, wind, 1)
        supervisor.tick(active, wind, 1)

        check(
            "Energy history recorded",
            len(supervisor.energy_history) == 1
        )

        row = supervisor.energy_history[0]

        check(
            "Candidate never activated",
            not row["activated"]
        )

        risks = [
            event for event in supervisor.events
            if event["status"] == "MISSION_RISK"
        ]

        check(
            "Mission-risk event correctly emitted",
            len(risks) == int(expected == "INFEASIBLE")
        )

        check(
            "Supervisor preserves navigation",
            signature(active) == before
        )

    print("\n" + "=" * 65)
    print(f"TOTAL CHECKS PASSED: {passed} / 30")
    print("ALL MISSION RISK INTEGRATION TESTS PASSED")


if __name__ == "__main__":
    main()
