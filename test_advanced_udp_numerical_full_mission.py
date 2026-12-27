import time
import math
import json
import multiprocessing as mp

from statistics import mean

import test_advanced_udp_commands as base

from test_advanced_udp_numerical_commands import (
    NumericalRig,
    physical,
    child_pids,
    save,
)

from test_advanced_udp_numerical_command_lifecycle import (
    command,
    observe_frozen,
)

from advanced_qgc_telemetry import translate_snapshot

M = base.M

START = base.START
DENIED = base.DENIED

check = base.check
group = base.group

ORIGIN = (54.18, 12.09)


def close_enough(a, b, tolerance=1e-7):

    return math.isclose(
        a,
        b,
        rel_tol=0.0,
        abs_tol=tolerance,
    )


def mission_probe(r):

    started = time.monotonic()

    r.client.mav.mission_request_list_send(
        42, 1, 0
    )

    reply = r.receive("MISSION_COUNT")

    if reply.count != 3:

        raise AssertionError(
            "Mission count changed unexpectedly"
        )

    if (
        reply.target_system,
        reply.target_component,
    ) != (255, 190):

        raise AssertionError(
            "Incorrect mission response destination"
        )

    return (
        time.monotonic() - started
    ) * 1000


def main():

    baseline = base.resources()

    trajectory = []
    probe_latencies = []
    results = {}

    with NumericalRig() as r:

        group("A: Genuine numerical mission preparation")

        r.phase = "PREPARATION"

        started = time.monotonic()

        r.upload()

        results["preparation_seconds"] = (
            time.monotonic() - started
        )

        check(
            len(r.preparation_children) >= 1,
            "Actual numerical preparation child observed",
        )

        check(
            not (
                r.preparation_children
                & child_pids()
            ),
            "Preparation child released before execution",
        )

        check(
            r.coordinator.status == "READY",
            "Actual mission READY",
        )

        check(
            not r.handler.armed,
            "Mission initially unauthorized",
        )

        generation = r.coordinator.generation

        config = r.coordinator.upload.config

        targets = config.local_targets()

        check(
            len(targets) == 2,
            "Exactly two mandatory navigation targets",
        )

        check(
            config.initial_soc == 80.0,
            "Initial SOC preserved",
        )

        check(
            config.deadline_s == 300.0,
            "Mission deadline preserved",
        )

        save(
            "prepared_state.json",
            r.coordinator.get_state(),
        )

        results["mandatory_targets"] = targets

        group("B: Genuine MAVLink authorization and START")

        r.authorize()

        r.phase = "EXECUTION"

        origin = time.monotonic()

        results["start_command"] = command(
            r,
            "START",
            START,
            0,
            "RUNNING",
        )

        check(
            r.handler.armed,
            "Numerical execution authorized",
        )

        check(
            r.handler.manager.submitted == 1,
            "Exactly one START operation submitted",
        )

        check(
            r.handler.manager.completed == 1,
            "Exactly one START operation completed",
        )

        group("C: Complete numerical navigation")

        previous_time = -1.0
        previous_index = 0

        observed_indices = set()

        optimization_pending_observed = False
        candidate_pending_observed = False

        maximum_route_activations = 0

        next_sample = origin
        next_probe = origin
        next_report = origin

        while True:

            r.pump()

            now = time.monotonic()

            if now - origin > 150.0:

                raise TimeoutError(
                    "Full mission exceeded 150-second "
                    "experimental waiting budget"
                )

            state = r.coordinator.get_state()

            status = state["status"]

            if status not in (
                "RUNNING",
                "SUCCESS",
            ):

                raise RuntimeError(
                    "Unexpected numerical state: "
                    + str(state)
                )

            if r.service.closing:

                raise RuntimeError(
                    "Unexpected communication shutdown"
                )

            if (
                now >= next_sample
                or status == "SUCCESS"
            ):

                sample = physical(state)

                if sample["time_s"] < previous_time:

                    raise AssertionError(
                        "Simulation clock regressed"
                    )

                if (
                    sample["waypoint_index"]
                    < previous_index
                ):

                    raise AssertionError(
                        "Waypoint progress regressed"
                    )

                if not all(
                    math.isfinite(sample[key])
                    for key in (
                        "time_s",
                        "x",
                        "y",
                        "heading",
                        "speed_mps",
                        "energy_wh",
                        "soc_percent",
                    )
                ):

                    raise AssertionError(
                        "Nonfinite numerical quantity"
                    )

                if not (
                    0 <= sample["soc_percent"] <= 100
                    and sample["energy_wh"] >= 0
                ):

                    raise AssertionError(
                        "Invalid battery state"
                    )

                previous_time = sample["time_s"]

                previous_index = (
                    sample["waypoint_index"]
                )

                observed_indices.add(
                    previous_index
                )

                translated = translate_snapshot(
                    state,
                    ORIGIN,
                )

                telemetry = translated["telemetry"]

                if telemetry is None:

                    raise AssertionError(
                        "Numerical telemetry unavailable"
                    )

                optimization_pending = bool(
                    state["optimization_pending"]
                )

                candidate_pending = bool(
                    state["candidate_pending"]
                )

                route_activations = (
                    state["route_activations"]
                )

                optimization_pending_observed |= (
                    optimization_pending
                )

                candidate_pending_observed |= (
                    candidate_pending
                )

                maximum_route_activations = max(
                    maximum_route_activations,
                    route_activations,
                )

                trajectory.append({
                    "wall_time_s": now - origin,
                    **sample,
                    "latitude": telemetry["latitude"],
                    "longitude": telemetry["longitude"],
                    "optimization_pending": (
                        optimization_pending
                    ),
                    "candidate_pending": (
                        candidate_pending
                    ),
                    "route_activations": (
                        route_activations
                    ),
                    "route": translated["route"],
                })

                next_sample = now + .1

            if status == "SUCCESS":

                break

            if not r.handler.armed:

                raise AssertionError(
                    "Running mission lost authorization"
                )

            if now >= next_probe:

                probe_latencies.append(
                    mission_probe(r)
                )

                next_probe = time.monotonic() + .5

            if now >= next_report:

                print(
                    "NAVIGATION | "
                    f"wall={now-origin:.2f}s | "
                    f"simulation={state['time_s']:.2f}s | "
                    f"waypoint={state['waypoint_index']}/2 | "
                    f"SOC={state['soc_percent']:.6f}% | "
                    f"activations={state['route_activations']}",
                    flush=True,
                )

                next_report = now + 5.0

            time.sleep(.005)

        r.wait(
            lambda: (
                r.coordinator.status == "SUCCESS"
                and r.handler.pending_count == 0
            ),
            "Terminal numerical SUCCESS",
            timeout=10.0,
        )

        execution_wall = time.monotonic() - origin

        final = r.coordinator.get_state()

        diagnostics = r.coordinator.get_diagnostics()

        # Preserve evidence before subsequent assertions.

        save("trajectory.json", trajectory)

        save("final_state.json", final)

        save(
            "final_diagnostics.json",
            diagnostics,
        )

        save(
            "final_communication_diagnostics.json",
            r.service.get_diagnostics(),
        )

        check(
            len(trajectory) > 10,
            "Complete numerical trajectory collected",
        )

        check(
            len(r.execution_children) >= 1,
            "Actual numerical optimization child observed",
        )

        check(
            len(probe_latencies) >= 10,
            "Repeated genuine UDP probes completed",
        )

        check(
            observed_indices == {0, 1, 2},
            "All waypoint progress stages observed",
        )

        check(
            r.coordinator.generation == generation
            and r.coordinator.backend_generation
            == generation,
            "Mission generation preserved",
        )

        group("D: Terminal mission and waypoint validation")

        check(
            final["simulation_only"] is True,
            "Execution remains simulation-only",
        )

        check(
            final["status"] == "SUCCESS",
            "Actual numerical mission SUCCESS",
        )

        check(
            final["waypoint_index"] == 2
            and final["waypoint_count"] == 2,
            "Both mandatory waypoints reached",
        )

        arrivals = tuple(
            tuple(p)
            for p in final["reached_waypoints"]
        )

        check(
            arrivals == targets,
            "Mandatory waypoint arrival order preserved",
        )

        check(
            0 < final["time_s"] <= config.deadline_s,
            "Mission completed within deadline",
        )

        displacement = math.hypot(
            final["vessel"]["x"],
            final["vessel"]["y"],
        )

        check(
            displacement > 1.0,
            "Actual vessel displacement confirmed",
        )

        terminal_translation = translate_snapshot(
            final,
            ORIGIN,
        )

        check(
            terminal_translation["route"] == [],
            "Terminal visualization route cleared",
        )

        check(
            terminal_translation["telemetry"][
                "reported_speed_mps"
            ] == 0.0,
            "Terminal reported velocity zero",
        )

        group("E: Complete battery energy accounting")

        battery = final["battery"]

        initial_energy = battery["initial_energy_wh"]

        final_energy = final["energy_wh"]

        gain = final["battery_gain_wh"]

        generated = battery["generated_energy_wh"]

        served = battery["served_load_energy_wh"]

        motor = battery["motor_energy_wh"]

        auxiliary = battery["auxiliary_energy_wh"]

        losses = battery["battery_losses_wh"]

        unused = battery["unused_generation_wh"]

        unmet = battery["unmet_demand_wh"]

        independent_residual = (
            initial_energy
            + generated
            - served
            - losses
            - unused
            - final_energy
        )

        check(
            close_enough(initial_energy, 800.0),
            "Initial battery energy equals 800 Wh",
        )

        check(
            close_enough(
                final_energy,
                battery["remaining_energy_wh"],
            ),
            "Snapshot and battery energy agree",
        )

        check(
            close_enough(
                final_energy - initial_energy,
                gain,
            ),
            "Battery gain matches energy difference",
        )

        check(
            close_enough(
                final["soc_percent"],
                final_energy / 1000.0 * 100.0,
            ),
            "SOC consistent with 1000 Wh capacity",
        )

        check(
            close_enough(
                battery["soc_percent"],
                final["soc_percent"],
            ),
            "Battery and snapshot SOC agree",
        )

        check(
            close_enough(
                battery["elapsed_time_s"],
                final["time_s"],
            ),
            "Battery and simulation clocks agree",
        )

        check(
            close_enough(
                battery["net_energy_consumed_wh"],
                -gain,
            ),
            "Net energy consumption sign consistent",
        )

        check(
            close_enough(
                battery["requested_load_energy_wh"],
                served + unmet,
            ),
            "Requested load accounting consistent",
        )

        check(
            close_enough(
                battery["requested_load_energy_wh"],
                motor + auxiliary,
            ),
            "Motor and auxiliary energy accounting",
        )

        check(
            abs(
                battery["energy_balance_error_wh"]
            ) <= 1e-7,
            "Reported energy balance residual negligible",
        )

        check(
            abs(independent_residual) <= 1e-7,
            "Independent energy conservation verified",
        )

        check(
            all(
                math.isfinite(value)
                and value >= -1e-9
                for value in (
                    generated,
                    served,
                    motor,
                    auxiliary,
                    losses,
                    unused,
                    unmet,
                )
            ),
            "Energy accounting quantities physically valid",
        )

        check(
            unmet <= 1e-7,
            "No unmet electrical demand",
        )

        results["battery"] = {
            "initial_energy_wh": initial_energy,
            "final_energy_wh": final_energy,
            "net_gain_wh": gain,
            "final_soc_percent": final["soc_percent"],
            "generated_energy_wh": generated,
            "served_load_energy_wh": served,
            "motor_energy_wh": motor,
            "auxiliary_energy_wh": auxiliary,
            "battery_losses_wh": losses,
            "unused_generation_wh": unused,
            "unmet_demand_wh": unmet,
            "independent_residual_wh": (
                independent_residual
            ),
            "reported_residual_wh": (
                battery["energy_balance_error_wh"]
            ),
        }

        group("F: MPC and navigation timing diagnostics")

        nav = final["navigation_metrics"]

        ticks = nav["ticks"]

        running_ticks = nav["running_ticks"]

        misses = nav["deadline_misses"]

        overruns = nav["overruns"]

        check(
            ticks >= running_ticks > 0,
            "Navigation tick counters consistent",
        )

        check(
            0 <= misses <= ticks,
            "Deadline miss counter valid",
        )

        check(
            0 <= overruns <= ticks,
            "Computation overrun counter valid",
        )

        check(
            all(
                math.isfinite(nav[key])
                and nav[key] >= 0
                for key in (
                    "maximum_tick_seconds",
                    "maximum_lateness_seconds",
                    "maximum_response_seconds",
                )
            ),
            "Navigation timing quantities valid",
        )

        check(
            close_enough(
                running_ticks * .1,
                final["time_s"],
                tolerance=1e-5,
            ),
            "Running ticks agree with integration clock",
        )

        check(
            final["route_activations"]
            >= maximum_route_activations,
            "Route activation counter consistent",
        )

        results["mpc"] = {
            "optimization_pending_observed": (
                optimization_pending_observed
            ),
            "candidate_pending_observed": (
                candidate_pending_observed
            ),
            "route_activations": (
                final["route_activations"]
            ),
            "energy_rejections": (
                final["energy_rejections"]
            ),
            "mission_version": (
                final["mission_version"]
            ),
            "energy_threshold_wh": (
                final["energy_threshold_wh"]
            ),
        }

        results["navigation"] = {
            **nav,
            "integration_period_s": .1,
            "deadline_compliance_percent": (
                100.0 * (ticks - misses) / ticks
            ),
        }

        print(
            "NAVIGATION TIMING:",
            json.dumps(
                results["navigation"],
                indent=2,
            ),
        )

        print(
            "MPC DIAGNOSTICS:",
            json.dumps(
                results["mpc"],
                indent=2,
            ),
        )

        group("G: Terminal authorization and replay rejection")

        check(
            not r.handler.armed,
            "SUCCESS automatically removes authorization",
        )

        submitted = r.handler.manager.submitted

        r.send(START)

        r.ack(START, DENIED)

        r.send(
            START,
            confirmation=1,
        )

        r.ack(START, DENIED)

        check(
            r.handler.manager.submitted == submitted,
            "Completed mission cannot restart or replay START",
        )

        check(
            r.coordinator.status == "SUCCESS",
            "Rejected commands preserve SUCCESS",
        )

        group("H: Frozen terminal numerical state")

        terminal_timeline = []

        _, _, terminal_metrics = observe_frozen(
            r,
            "SUCCESS",
            2.0,
            terminal_timeline,
            origin,
        )

        results["terminal_observation"] = (
            terminal_metrics
        )

        save(
            "terminal_timeline.json",
            terminal_timeline,
        )

        terminal_probe = mission_probe(r)

        check(
            not r.service.closing,
            "Communication available after mission completion",
        )

        group("I: Communication and transaction consistency")

        check(
            r.handler.manager.submitted == 1,
            "Only one numerical command submitted",
        )

        check(
            r.handler.manager.completed == 1,
            "Only one numerical command completed",
        )

        check(
            r.handler.pending_count == 0,
            "No pending command transactions",
        )

        check(
            r.handler.manager.correlation_errors == 0,
            "No command correlation errors",
        )

        check(
            r.handler.ack_errors == 0,
            "No command ACK transmission errors",
        )

        check(
            r.handler.acks_sent == len(r.received_acks),
            "Every emitted command ACK observed",
        )

        check(
            r.service.command_fault is None,
            "No communication command fault",
        )

        check(
            r.service.lifecycle_shutdowns == 0,
            "No unexpected lifecycle shutdown",
        )

        results["execution"] = {
            "wall_time_s": execution_wall,
            "simulation_time_s": final["time_s"],
            "mission_deadline_s": config.deadline_s,
            "final_displacement_m": displacement,
            "trajectory_samples": len(trajectory),
            "observed_waypoint_indices": sorted(
                observed_indices
            ),
            "reached_waypoints": arrivals,
        }

        results["communication"] = {
            "execution_probe_count": len(
                probe_latencies
            ),
            "execution_probe_mean_ms": mean(
                probe_latencies
            ),
            "execution_probe_max_ms": max(
                probe_latencies
            ),
            "terminal_mission_probe_ms": (
                terminal_probe
            ),
            "mean_step_ms": (
                mean(r.step_times) * 1000
            ),
            "maximum_step_ms": (
                max(r.step_times) * 1000
            ),
        }

        results["preparation_children"] = sorted(
            r.preparation_children
        )

        results["execution_children"] = sorted(
            r.execution_children
        )

        # Historical reference, not a pass/fail criterion.

        reference_gain = 1.347214

        reference_duration = 72.6

        results["historical_reference_comparison"] = {
            "reference_gain_wh": reference_gain,
            "actual_gain_wh": gain,
            "gain_difference_wh": (
                gain - reference_gain
            ),
            "reference_duration_s": (
                reference_duration
            ),
            "actual_duration_s": final["time_s"],
            "duration_difference_s": (
                final["time_s"] - reference_duration
            ),
        }

        save(
            "full_mission_metrics.json",
            results,
        )

        save(
            "udp_probe_latencies.json",
            probe_latencies,
        )

        print(
            "FULL MISSION METRICS:",
            json.dumps(
                results,
                indent=2,
            ),
        )

        group("J: Confirmed backend shutdown")

    group("K: Complete OS resource verification")

    deadline = time.monotonic() + 10.0

    current = base.resources()

    while time.monotonic() < deadline:

        current = base.resources()

        if current == baseline:

            break

        time.sleep(.05)

    check(
        current["sockets"] == baseline["sockets"],
        "No additional process-owned network sockets",
    )

    check(
        current["threads"] == baseline["threads"],
        "No additional Python threads",
    )

    check(
        current["children"] == baseline["children"],
        "No additional multiprocessing children",
    )

    check(
        base.groups == 11,
        "All eleven experiment groups executed",
    )

    print("\n========== VALIDATION SUMMARY ==========")

    print(
        f"EXPERIMENT GROUPS: {base.groups} / 11"
    )

    print(
        f"PASSED: {base.checks} / {base.checks}"
    )


if __name__ == "__main__":

    mp.freeze_support()

    main()
