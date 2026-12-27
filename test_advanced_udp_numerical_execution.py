"""Genuine MAVLink UDP to numerical mission preparation."""

import os

os.environ["MAVLINK20"] = "1"

import json
import math
import time
import socket
import threading
import multiprocessing as mp
from pathlib import Path
from statistics import mean

import psutil

from pymavlink import mavutil

from advanced_mission_protocol import AdvancedMissionReceiver
from advanced_qgc_communication import AdvancedCommunication
from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_replacement import MissionReplacementCoordinator
from coordinate_transform import LocalCoordinateFrame


M = mavutil.mavlink
checks = []

ORIGIN = (54.18, 12.09)


def check(label, condition):
    ok = bool(condition)
    checks.append(ok)
    print(
        ("PASS" if ok else "FAIL") + " | " + label,
        flush=True,
    )
    if not ok:
        raise AssertionError(label)


def settings():
    return dict(
        vessel_position=ORIGIN,
        initial_soc=80.0,
        initial_speed_mps=1.0,
        deadline_s=300.0,
        wind_mode="MANUAL",
        wind_speed=7.0,
        wind_direction=270.0,
    )


def main():

    process = psutil.Process()

    def sockets():
        return {
            (str(c.laddr), str(c.raddr), c.status)
            for c in process.net_connections(kind="inet")
        }

    def children():
        return {
            p.pid for p in process.children(recursive=True)
            if p.is_running()
        }

    def threads():
        return {
            t.ident for t in threading.enumerate()
        }

    before_sockets = sockets()
    before_children = children()
    before_threads = threads()

    server = None
    client = None
    service = None
    coordinator = None

    metrics = {}
    samples = []
    observed_children = set()

    try:

        print("\nEXPERIMENT A: Genuine backend initialization")

        server = mavutil.mavlink_connection(
            "udpin:127.0.0.1:0",
            source_system=42,
            source_component=1,
        )

        client = mavutil.mavlink_connection(
            "udpin:127.0.0.1:0",
            source_system=255,
            source_component=190,
        )

        server_address = server.port.getsockname()
        client_address = client.port.getsockname()

        client.clients.add(server_address)
        client.clients_last_alive[server_address] = time.time()

        dispatcher = AdvancedQGCDispatcher()

        coordinator = MissionReplacementCoordinator(
            dispatcher
        )

        receiver = AdvancedMissionReceiver(
            server,
            coordinator,
            settings,
            M,
        )

        service = AdvancedCommunication(
            server,
            receiver,
            coordinator,
            maximum_messages=64,
        )

        check(
            "Genuine UDP server",
            isinstance(server.port, socket.socket),
        )

        check(
            "Distinct UDP ports",
            server_address[1] != client_address[1],
        )

        check(
            "MAVLink 2 selected",
            str(M.WIRE_PROTOCOL_VERSION) == "2.0",
        )

        check(
            "Actual coordinator initially idle",
            coordinator.status == "IDLE",
        )

        check(
            "Initial START unavailable",
            not service.ready,
        )

        print("SERVER:", server_address)
        print("CLIENT:", client_address)

        def step():

            started = time.monotonic()

            status = service.step()

            samples.append(
                time.monotonic() - started
            )

            if status in ("ERROR", "FAILED"):
                raise RuntimeError(
                    f"{status}: {coordinator.error}; "
                    f"{coordinator.get_state()}"
                )

            return status

        def receive(kind, timeout=5.0):

            deadline = time.monotonic() + timeout

            while time.monotonic() < deadline:

                step()

                for _ in range(64):

                    message = client.recv_match(
                        blocking=False
                    )

                    if message is None:
                        break

                    if message.get_type() == kind:
                        return message

                time.sleep(0.005)

            raise TimeoutError(
                f"No {kind} within {timeout}s"
            )

        def wait(predicate, timeout=180.0):

            deadline = time.monotonic() + timeout

            while time.monotonic() < deadline:

                step()

                if predicate():
                    return

                time.sleep(0.01)

            raise TimeoutError(
                f"Backend status: {coordinator.status}; "
                f"state: {coordinator.get_state()}"
            )

        def rejected_start():

            try:
                service.start()
            except RuntimeError:
                return True

            return False

        def download_count():

            client.mav.mission_request_list_send(
                42, 1, 0
            )

            return receive("MISSION_COUNT")

        frame = LocalCoordinateFrame(*ORIGIN)

        points = [
            ORIGIN,
            frame.local_to_gps(0.0, 15.0),
            frame.local_to_gps(10.0, 60.0),
        ]

        encoded_points = tuple(
            (
                round(lat * 1e7) / 1e7,
                round(lon * 1e7) / 1e7,
            )
            for lat, lon in points
        )

        print("\nEXPERIMENT B: Genuine mission upload")

        started = time.monotonic()

        client.mav.mission_count_send(
            42, 1, len(points), 0
        )

        for seq, (lat, lon) in enumerate(points):

            request = receive(
                "MISSION_REQUEST_INT"
            )

            check(
                f"Correct requested sequence {seq}",
                request.seq == seq,
            )

            check(
                f"Request {seq} addressed to GCS",
                request.target_system == 255
                and request.target_component == 190,
            )

            check(
                f"No acceptance before item {seq}",
                coordinator.generation == 0,
            )

            check(
                f"START blocked before item {seq}",
                rejected_start(),
            )

            client.mav.mission_item_int_send(
                42,
                1,
                seq,
                5,
                M.MAV_CMD_NAV_WAYPOINT,
                0,
                1,
                0, 0, 0, 0,
                round(lat * 1e7),
                round(lon * 1e7),
                0,
                0,
            )

        ack = receive("MISSION_ACK")

        metrics["upload_round_trip_s"] = (
            time.monotonic() - started
        )

        check(
            "Genuine accepted mission ACK",
            ack.type == M.MAV_MISSION_ACCEPTED,
        )

        check(
            "Correct ACK destination",
            ack.target_system == 255
            and ack.target_component == 190,
        )

        check(
            "Exactly one mission generation",
            coordinator.generation == 1,
        )

        check(
            "Upload transaction released",
            not receiver.receiving,
        )

        check(
            "Three stored MAVLink mission items",
            len(receiver.items) == 3,
        )

        config = coordinator.upload.config

        check(
            "Two mandatory navigation waypoints",
            len(config.waypoints) == 2,
        )

        check(
            "Encoded waypoint coordinates preserved",
            config.waypoints == encoded_points[1:],
        )

        check(
            "Planned Home preserved",
            coordinator.upload.planned_home
            == encoded_points[0],
        )

        check(
            "Actual vessel origin preserved",
            config.origin == ORIGIN,
        )

        check(
            "Initial SOC preserved",
            config.initial_soc == 80.0,
        )

        check(
            "Deadline preserved",
            config.deadline_s == 300.0,
        )

        check(
            "Upload ACK does not authorize START",
            not service.ready,
        )

        check(
            "START rejected during preparation",
            rejected_start(),
        )

        print(
            "UPLOAD ROUND TRIP:",
            metrics["upload_round_trip_s"],
        )

        print("\nEXPERIMENT C: Genuine numerical preparation")

        wait(
            lambda: (
                coordinator.get_state()["status"]
                == "PREPARING"
                and coordinator.get_state().get(
                    "preparation_pending", False
                )
            ),
            timeout=30.0,
        )

        check(
            "Actual preparation pending",
            coordinator.get_state()[
                "preparation_pending"
            ],
        )

        check(
            "Preparation generation correct",
            coordinator.backend_generation == 1,
        )

        preparation_started = time.monotonic()

        next_probe = preparation_started
        probe_latencies = []
        pending_probes = 0

        last_print = -5.0

        while not service.ready:

            step()

            elapsed = (
                time.monotonic() - preparation_started
            )

            if elapsed > 180.0:
                raise TimeoutError(
                    "Numerical preparation exceeded "
                    "180-second test budget"
                )

            observed_children.update(
                children() - before_children
            )

            if time.monotonic() >= next_probe:

                was_pending = (
                    coordinator.get_state().get(
                        "preparation_pending", False
                    )
                )

                probe_started = time.monotonic()

                reply = download_count()

                latency = (
                    time.monotonic() - probe_started
                )

                probe_latencies.append(latency)

                check(
                    "Mission download responsive "
                    f"during preparation: "
                    f"{latency * 1000:.3f} ms",
                    reply.count == 3,
                )

                if (
                    was_pending
                    and coordinator.get_state().get(
                        "preparation_pending", False
                    )
                ):
                    pending_probes += 1

                next_probe = time.monotonic() + 0.5

            if elapsed - last_print >= 5.0:

                print(
                    f"PREPARATION | "
                    f"elapsed={elapsed:.2f}s | "
                    f"status={coordinator.status} | "
                    f"children={sorted(observed_children)}",
                    flush=True,
                )

                last_print = elapsed

            time.sleep(0.01)

        metrics["preparation_wait_s"] = (
            time.monotonic() - preparation_started
        )

        metrics["upload_to_ready_s"] = (
            time.monotonic() - started
        )

        metrics["preparation_probe_count"] = len(
            probe_latencies
        )

        metrics["confirmed_pending_probes"] = (
            pending_probes
        )

        metrics["preparation_child_pids"] = sorted(
            observed_children
        )

        metrics["mean_probe_latency_ms"] = (
            mean(probe_latencies) * 1000
            if probe_latencies else None
        )

        metrics["maximum_probe_latency_ms"] = (
            max(probe_latencies) * 1000
            if probe_latencies else None
        )

        check(
            "Actual numerical child observed",
            bool(observed_children),
        )

        check(
            "Communication verified while child pending",
            pending_probes > 0,
        )

        check(
            "Genuine preparation reaches READY",
            coordinator.status == "READY",
        )

        check(
            "Current generation eligible for START",
            service.ready,
        )

        check(
            "Preparation no longer pending",
            not coordinator.get_state().get(
                "preparation_pending", False
            ),
        )

        check(
            "No unintended vessel execution",
            "vessel" not in coordinator.get_state(),
        )

        check(
            "Mission generation unchanged",
            coordinator.generation == 1
            and coordinator.backend_generation == 1,
        )

        wait(
            lambda: not (
                children() - before_children
            ),
            timeout=5.0,
        )

        check(
            "Preparation child released before START",
            not (children() - before_children),
        )

        print("\nEXPERIMENT D: Mission download after READY")

        reply = download_count()

        check(
            "Prepared mission count preserved",
            reply.count == 3,
        )

        for seq, point in enumerate(encoded_points):

            client.mav.mission_request_int_send(
                42, 1, seq, 0
            )

            item = receive("MISSION_ITEM_INT")

            check(
                f"Downloaded sequence {seq} correct",
                item.seq == seq,
            )

            check(
                f"Downloaded coordinates {seq} correct",
                (item.x / 1e7, item.y / 1e7)
                == point,
            )

        check(
            "Download does not invalidate readiness",
            service.ready,
        )

        check(
            "No unsolicited command acknowledgement",
            coordinator.collect_command_result()
            is None,
        )

        print("\nEXPERIMENT D2: Genuine vessel execution")

        from advanced_qgc_telemetry import translate_snapshot

        check(
            "Mission eligible before explicit START",
            service.ready,
        )

        execution_started = time.monotonic()

        queued = service.start()

        check(
            "START command queued",
            queued is True,
        )

        check(
            "Duplicate START immediately prohibited",
            not service.ready and rejected_start(),
        )

        command_result = None

        deadline = time.monotonic() + 15.0

        while time.monotonic() < deadline:

            step()

            command_result = (
                coordinator.collect_command_result()
            )

            if command_result is not None:
                break

            time.sleep(0.005)

        check(
            "Actual START acknowledgement received",
            command_result is not None,
        )

        print("START RESULT:", command_result)

        check(
            "Actual START accepted",
            command_result["command"] == "start"
            and command_result["accepted"] is True,
        )

        check(
            "START acknowledgement generation correct",
            command_result["generation"] == 1,
        )

        metrics["start_acknowledgement_ms"] = (
            time.monotonic() - execution_started
        ) * 1000

        wait(
            lambda: (
                coordinator.get_state()["status"]
                == "RUNNING"
            ),
            timeout=10.0,
        )

        check(
            "Actual numerical vessel running",
            "vessel" in coordinator.get_state(),
        )

        check(
            "Simulation-only execution",
            coordinator.get_state()["simulation_only"]
            is True,
        )

        check(
            "START unavailable during navigation",
            not service.ready,
        )

        execution_samples = []
        execution_probe_latencies = []
        execution_children = set()
        observed_progress = set()

        next_probe = time.monotonic()
        next_sample = time.monotonic()
        next_report = time.monotonic()

        previous_time = -1.0
        previous_index = 0

        initial_energy = 800.0

        while True:

            status = step()

            now = time.monotonic()

            if now - execution_started > 150.0:
                raise TimeoutError(
                    "Execution exceeded 150-second "
                    "experimental waiting budget"
                )

            state = coordinator.get_state()

            if state["status"] in (
                "ABORTED", "CLOSED", "FAILED"
            ):
                raise RuntimeError(
                    f"Unexpected execution state: {state}"
                )

            if state["status"] == "SUCCESS":
                break

            execution_children.update(
                children() - before_children
            )

            if now >= next_sample and "vessel" in state:

                translated = translate_snapshot(
                    state,
                    ORIGIN,
                )

                telemetry = translated["telemetry"]

                if telemetry is not None:

                    sim_time = telemetry["time_s"]
                    index = telemetry["waypoint_index"]

                    if sim_time < previous_time - 1e-9:
                        raise AssertionError(
                            "Simulation time regressed"
                        )

                    if index < previous_index:
                        raise AssertionError(
                            "Waypoint progress regressed"
                        )

                    previous_time = sim_time
                    previous_index = index

                    observed_progress.add(index)

                    execution_samples.append(
                        dict(
                            wall_time_s=(
                                now - execution_started
                            ),
                            simulation_time_s=sim_time,
                            latitude=telemetry["latitude"],
                            longitude=telemetry["longitude"],
                            x=telemetry["position"][0],
                            y=telemetry["position"][1],
                            heading_deg=telemetry["heading"],
                            speed_mps=telemetry["velocity"],
                            soc_percent=telemetry["soc"],
                            energy_wh=telemetry["energy_wh"],
                            battery_gain_wh=(
                                telemetry["battery_gain_wh"]
                            ),
                            waypoint_index=index,
                            waypoint_count=(
                                telemetry["waypoint_count"]
                            ),
                            optimization_pending=(
                                telemetry["optimization_pending"]
                            ),
                            candidate_pending=(
                                telemetry["candidate_pending"]
                            ),
                            route_activations=(
                                telemetry["route_activations"]
                            ),
                            route=translated["route"],
                        )
                    )

                next_sample = now + 0.1

            if now >= next_probe:

                probe_started = time.monotonic()

                reply = download_count()

                latency_ms = (
                    time.monotonic() - probe_started
                ) * 1000

                execution_probe_latencies.append(
                    latency_ms
                )

                if reply.count != 3:
                    raise AssertionError(
                        "Mission changed during execution"
                    )

                next_probe = time.monotonic() + 0.5

            if now >= next_report:

                print(
                    "NAVIGATION | "
                    f"wall={now-execution_started:.2f}s | "
                    f"simulation={state.get('time_s', 0):.2f}s | "
                    f"waypoint={state.get('waypoint_index', 0)}/2 | "
                    f"SOC={state.get('soc_percent', 0):.6f}% | "
                    f"status={status}",
                    flush=True,
                )

                next_report = now + 5.0

            time.sleep(0.005)

        wait(
            lambda: coordinator.status == "SUCCESS",
            timeout=10.0,
        )

        final_state = coordinator.get_state()
        final_diagnostics = coordinator.get_diagnostics()

        final_translation = translate_snapshot(
            final_state,
            ORIGIN,
        )

        final_telemetry = final_translation["telemetry"]

        print("\nFINAL VESSEL STATE:", final_state)
        print("\nFINAL DIAGNOSTICS:", final_diagnostics)

        check(
            "Actual mission completed successfully",
            coordinator.status == "SUCCESS"
            and final_state["status"] == "SUCCESS",
        )

        check(
            "Both mandatory waypoints reached",
            final_state["waypoint_index"] == 2
            and final_state["waypoint_count"] == 2,
        )

        targets = config.local_targets()

        arrivals = tuple(
            tuple(p)
            for p in final_state["reached_waypoints"]
        )

        check(
            "Mandatory waypoint arrival order preserved",
            arrivals == targets,
        )

        check(
            "Execution completed within mission deadline",
            0 < final_state["time_s"] <= config.deadline_s,
        )

        check(
            "Genuine vessel trajectory recorded",
            len(execution_samples) > 10,
        )

        displacement = math.hypot(
            final_state["vessel"]["x"],
            final_state["vessel"]["y"],
        )

        check(
            "Actual vessel displacement observed",
            displacement > 1.0,
        )

        check(
            "Numerical execution child observed",
            bool(execution_children),
        )

        check(
            "UDP remained responsive during execution",
            len(execution_probe_latencies) > 0,
        )

        check(
            "Simulation time and waypoint progress monotonic",
            True,
        )

        check(
            "Mission generation unchanged during execution",
            coordinator.generation == 1
            and coordinator.backend_generation == 1,
        )

        final_energy = final_state["energy_wh"]
        final_gain = final_state["battery_gain_wh"]
        final_soc = final_state["soc_percent"]

        check(
            "Final battery energy finite",
            math.isfinite(final_energy),
        )

        check(
            "Battery gain matches energy difference",
            math.isclose(
                final_energy - initial_energy,
                final_gain,
                abs_tol=1e-8,
                rel_tol=0.0,
            ),
        )

        check(
            "Final SOC physically valid",
            0.0 <= final_soc <= 100.0,
        )

        check(
            "SOC consistent with battery energy",
            math.isclose(
                final_soc,
                final_energy / 1000.0 * 100.0,
                abs_tol=1e-7,
                rel_tol=0.0,
            ),
        )

        check(
            "Terminal geographic telemetry available",
            final_telemetry is not None,
        )

        check(
            "Terminal route cleared",
            final_translation["route"] == [],
        )

        check(
            "Terminal reported speed zero",
            final_telemetry["reported_speed_mps"] == 0.0,
        )

        check(
            "Completed mission cannot START again",
            rejected_start(),
        )

        check(
            "No duplicate command acknowledgement",
            coordinator.collect_command_result() is None,
        )

        metrics["execution_wall_time_s"] = (
            time.monotonic() - execution_started
        )

        metrics["execution_simulation_time_s"] = (
            final_state["time_s"]
        )

        metrics["execution_child_pids"] = sorted(
            execution_children
        )

        metrics["execution_probe_count"] = len(
            execution_probe_latencies
        )

        metrics["execution_mean_probe_ms"] = mean(
            execution_probe_latencies
        )

        metrics["execution_max_probe_ms"] = max(
            execution_probe_latencies
        )

        metrics["execution_trajectory_samples"] = len(
            execution_samples
        )

        metrics["observed_waypoint_progress"] = sorted(
            observed_progress
        )

        metrics["final_energy_wh"] = final_energy
        metrics["final_battery_gain_wh"] = final_gain
        metrics["final_soc_percent"] = final_soc
        metrics["final_displacement_m"] = displacement

        evidence = Path(
            os.environ.get(
                "SAILWINT_EXECUTION_EVIDENCE",
                "data/chapter18/execution_evidence",
            )
        )

        evidence.mkdir(
            parents=True,
            exist_ok=True,
        )

        with (evidence / "trajectory.json").open(
            "w", encoding="utf-8"
        ) as f:
            json.dump(
                execution_samples,
                f,
                indent=2,
                default=str,
            )

        with (evidence / "final_state.json").open(
            "w", encoding="utf-8"
        ) as f:
            json.dump(
                final_state,
                f,
                indent=2,
                default=str,
            )

        with (evidence / "final_diagnostics.json").open(
            "w", encoding="utf-8"
        ) as f:
            json.dump(
                final_diagnostics,
                f,
                indent=2,
                default=str,
            )

        print(
            "EXECUTION EVIDENCE:",
            evidence.resolve(),
        )

        print("\nEXPERIMENT E: Genuine mission clearing")

        client.mav.mission_clear_all_send(
            42, 1, 0
        )

        ack = receive("MISSION_ACK")

        check(
            "Clear accepted over genuine UDP",
            ack.type == M.MAV_MISSION_ACCEPTED,
        )

        check(
            "Clear invalidates START immediately",
            not service.ready,
        )

        wait(
            lambda: (
                coordinator.status == "IDLE"
                and not dispatcher.busy
            ),
            timeout=30.0,
        )

        check(
            "Prepared mission retired",
            coordinator.backend_generation is None,
        )

        check(
            "Coordinator upload cleared",
            coordinator.upload is None,
        )

        check(
            "Generation incremented exactly once",
            coordinator.generation == 2,
        )

        check(
            "Empty mission confirmed over UDP",
            download_count().count == 0,
        )

        check(
            "Cleared mission cannot START",
            rejected_start(),
        )

        metrics["communication"] = (
            service.get_diagnostics()
        )

        metrics["mean_step_ms"] = (
            mean(samples) * 1000
        )

        metrics["maximum_step_ms"] = (
            max(samples) * 1000
        )

        metrics["step_samples"] = len(samples)

    finally:

        print("\nEXPERIMENT F: Confirmed shutdown")

        try:

            if service is not None:

                closed = service.shutdown(
                    timeout=15.0
                )

                if not closed:
                    closed = service.shutdown(
                        timeout=15.0
                    )

                check(
                    "Genuine backend shutdown confirmed",
                    closed,
                )

                check(
                    "Coordinator CLOSED",
                    coordinator.status == "CLOSED",
                )

                check(
                    "Communication CLOSED",
                    service.closed,
                )

                check(
                    "Server socket released",
                    server.port.fileno() == -1,
                )

            elif server is not None:
                server.close()

        finally:

            if client is not None:
                client.close()

    print("\nEXPERIMENT G: Resource verification")

    deadline = time.monotonic() + 5.0

    while time.monotonic() < deadline:

        if (
            not (children() - before_children)
            and not (threads() - before_threads)
            and not (sockets() - before_sockets)
        ):
            break

        time.sleep(0.05)

    check(
        "No additional OS child processes",
        not (children() - before_children),
    )

    check(
        "No additional threads",
        not (threads() - before_threads),
    )

    check(
        "No additional network sockets",
        not (sockets() - before_sockets),
    )

    print("\n========== NUMERICAL INTEGRATION METRICS ==========")

    print(
        json.dumps(metrics, indent=2),
        flush=True,
    )

    print(
        f"\nGENUINE NUMERICAL EXECUTION CHECKS PASSED: "
        f"{sum(checks)} / {len(checks)}"
    )

    return 0


if __name__ == "__main__":
    mp.freeze_support()
    raise SystemExit(main())
