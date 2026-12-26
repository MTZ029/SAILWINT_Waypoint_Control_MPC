"""Simulation-only energy-aware MPC route acceptance."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class EnergyAcceptancePolicy:
    minimum_improvement_wh: float = 0.05
    numerical_tolerance_wh: float = 1e-9

    def __post_init__(self):
        if (
            not math.isfinite(self.minimum_improvement_wh)
            or self.minimum_improvement_wh < 0
        ):
            raise ValueError("Invalid energy threshold")

        if (
            not math.isfinite(self.numerical_tolerance_wh)
            or self.numerical_tolerance_wh < 0
        ):
            raise ValueError("Invalid numerical tolerance")


def decide_route_acceptance(
    incumbent,
    candidate,
    policy=EnergyAcceptancePolicy(),
):
    improvement = None

    incumbent_status = incumbent.get("status")
    candidate_status = candidate.get("status")

    def result(accepted, reason, mission_risk=False):
        return {
            "accepted": accepted,
            "reason": reason,
            "mission_risk": mission_risk,
            "incumbent_status": incumbent_status,
            "candidate_status": candidate_status,
            "improvement_wh": improvement,
            "threshold_wh": policy.minimum_improvement_wh,
        }

    valid_statuses = ("FEASIBLE", "INFEASIBLE")

    if (
        incumbent_status not in valid_statuses
        or candidate_status not in valid_statuses
    ):
        return result(False, "EVALUATION_ERROR")

    try:
        inc_initial = float(incumbent["initial_energy_wh"])
        cand_initial = float(candidate["initial_energy_wh"])

        inc_final = float(incumbent["final_energy_wh"])
        cand_final = float(candidate["final_energy_wh"])

    except (KeyError, TypeError, ValueError, OverflowError):
        return result(False, "INVALID_ENERGY_DATA")

    if not all(
        math.isfinite(value) and value >= 0
        for value in (
            inc_initial,
            cand_initial,
            inc_final,
            cand_final,
        )
    ):
        return result(False, "INVALID_ENERGY_DATA")

    if not math.isclose(
        inc_initial,
        cand_initial,
        rel_tol=0.0,
        abs_tol=policy.numerical_tolerance_wh,
    ):
        return result(False, "INITIAL_ENERGY_MISMATCH")

    if (
        incumbent.get("remaining_waypoints") is None
        or candidate.get("remaining_waypoints") is None
        or incumbent["remaining_waypoints"]
        != candidate["remaining_waypoints"]
    ):
        return result(False, "WAYPOINT_MISMATCH")

    if candidate_status == "INFEASIBLE":
        if incumbent_status == "INFEASIBLE":
            return result(
                False,
                "BOTH_ROUTES_INFEASIBLE",
                mission_risk=True,
            )

        return result(False, "CANDIDATE_INFEASIBLE")

    if incumbent_status == "INFEASIBLE":
        return result(True, "FEASIBILITY_IMPROVEMENT")

    improvement = cand_final - inc_final

    if improvement <= policy.numerical_tolerance_wh:
        return result(False, "NO_ENERGY_IMPROVEMENT")

    if (
        improvement + policy.numerical_tolerance_wh
        < policy.minimum_improvement_wh
    ):
        return result(False, "INSUFFICIENT_ENERGY_IMPROVEMENT")

    return result(True, "ENERGY_IMPROVEMENT")
