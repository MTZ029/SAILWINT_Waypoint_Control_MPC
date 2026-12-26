"""Simulation-only shared nonlinear route evaluation."""

from copy import deepcopy
from time import perf_counter
import math


def evaluate_route(
    active,
    wind,
    deadline,
    minimum_energy_wh=0.0,
):
    started = perf_counter()

    if not math.isfinite(deadline):
        raise ValueError("Invalid deadline")

    if (
        not math.isfinite(minimum_energy_wh)
        or minimum_energy_wh < 0
    ):
        raise ValueError("Invalid battery reserve")

    trial = deepcopy(active)

    battery = trial.vessel.battery

    initial_energy = battery.energy_wh
    minimum_energy = initial_energy
    initial_unmet = battery.total_unmet_demand_wh

    targets = tuple(
        leg.end
        for leg in trial.legs[trial.index:]
        if leg.mandatory
    )

    expected_arrivals = tuple(trial.arrivals) + targets

    steps = 0

    def finish(status, reason=""):
        return dict(
            status=status,
            reason=reason,
            initial_energy_wh=initial_energy,
            final_energy_wh=battery.energy_wh,
            net_energy_wh=initial_energy - battery.energy_wh,
            arrival_time=trial.vessel.time,
            minimum_energy_wh=minimum_energy,
            remaining_waypoints=targets,
            arrivals=tuple(trial.arrivals),
            rollout_steps=steps,
            additional_unmet_demand_wh=(
                battery.total_unmet_demand_wh
                - initial_unmet
            ),
            evaluation_seconds=perf_counter() - started,
        )

    if trial.status != "RUNNING":
        return finish("INFEASIBLE", "Inactive mission")

    if not targets:
        return finish("INFEASIBLE", "No remaining targets")

    if trial.vessel.time >= deadline:
        return finish("INFEASIBLE", "Deadline expired")

    if initial_energy <= minimum_energy_wh:
        return finish("INFEASIBLE", "Insufficient battery")

    try:
        while (
            trial.status == "RUNNING"
            and trial.vessel.time < deadline - 1e-8
        ):
            before = trial.vessel.time

            dt = min(0.1, deadline - before)

            trial.step(wind, dt)

            steps += 1

            minimum_energy = min(
                minimum_energy,
                battery.energy_wh,
            )

            if not math.isfinite(battery.energy_wh):
                return finish(
                    "ERROR",
                    "Nonfinite battery energy",
                )

            if battery.energy_wh < minimum_energy_wh:
                return finish(
                    "INFEASIBLE",
                    "Battery reserve violated",
                )

            if (
                battery.total_unmet_demand_wh
                - initial_unmet > 1e-8
            ):
                return finish(
                    "INFEASIBLE",
                    "Unmet electrical demand",
                )

            if trial.status == "FAILED":
                return finish(
                    "INFEASIBLE",
                    trial.reason or "Navigation failed",
                )

            if (
                trial.status == "RUNNING"
                and trial.vessel.time <= before
            ):
                return finish(
                    "ERROR",
                    "Rollout stalled",
                )

    except (ValueError, RuntimeError, ArithmeticError) as exc:
        return finish(
            "ERROR",
            "Rollout error: " + str(exc),
        )

    if trial.status != "SUCCESS":
        return finish(
            "INFEASIBLE",
            "Mission deadline exceeded",
        )

    if tuple(trial.arrivals) != expected_arrivals:
        return finish(
            "INFEASIBLE",
            "Mandatory waypoint mismatch",
        )

    if trial.vessel.time > deadline + 1e-8:
        return finish(
            "INFEASIBLE",
            "Arrival after deadline",
        )

    return finish("FEASIBLE")


# Preserve the existing public interface.
evaluate_incumbent = evaluate_route
