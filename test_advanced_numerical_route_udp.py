"""Actual numerical navigation with simultaneous route UDP."""

import os
import json
import math
import socket
import time
from pathlib import Path
from copy import deepcopy

import test_advanced_udp_commands as base

from test_advanced_udp_numerical_commands import (
    NumericalRig,
    child_pids,
)

from advanced_qgc_communication import AdvancedCommunication
from advanced_route_publisher import AdvancedRoutePublisher
from mpc_route_transmitter import MPCRouteTransmitter
from coordinate_transform import LocalCoordinateFrame

M = base.M

ORIGIN = (54.18, 12.09)

ROOT = Path(os.environ["SAILWINT_TEST_EVIDENCE"])

checks = 0


def check(condition, label):

    global checks

    if not condition:
        raise AssertionError(label)

    checks += 1
    print("PASS | " + label, flush=True)


def save(name, value):

    (ROOT / name).write_text(
        json.dumps(value, indent=2, default=str),
        encoding="utf-8",
    )


class RecordingTransport:

    def __init__(self, real):

        self.real = real
        self.records = []
        self.context = None

    def publish(self, state, frame):

        result = self.real.publish(state, frame)

        if result:

            self.records.append({
                "sequence": self.real.sequence,
                "state": deepcopy(state),
                "context": deepcopy(self.context),
                "wall_time": time.monotonic(),
            })

        return result

    def close(self):
        self.real.close()


class RecordingPublisher(AdvancedRoutePublisher):

    def __init__(self, transport):

        super().__init__(
            interval=0.5,
            transmitter=transport,
        )

        self.recording_transport = transport

    def update(self, snapshot, generation, origin=None):

        self.recording_transport.context = {
            "generation": generation,
            "snapshot": deepcopy(snapshot),
            "origin": origin,
        }

        return super().update(
            snapshot,
            generation,
            origin,
        )


class RouteNumericalRig(NumericalRig):

    def __init__(self):

        self.route_socket = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM,
        )

        self.route_socket.bind(("127.0.0.1", 0))
        self.route_socket.setblocking(False)

        self.packets = []
        self.trajectory = []
        self.activation_snapshots = []

        self.transmitter = MPCRouteTransmitter(
            port=self.route_socket.getsockname()[1],
        )

        self.transport = RecordingTransport(
            self.transmitter
        )

        self.publisher = RecordingPublisher(
            self.transport
        )

        try:

            super().__init__()

            self.service = AdvancedCommunication(
                self.server,
                self.receiver,
                self.coordinator,
                command_handler=self.handler,
                route_publisher=self.publisher,
            )

        except BaseException:

            self.publisher.close()
            self.route_socket.close()

            raise

    def drain_routes(self):

        while True:

            try:

                raw, address = self.route_socket.recvfrom(
                    65535
                )

            except BlockingIOError:

                break

            if address[0] != "127.0.0.1":
                raise AssertionError("Non-loopback packet")

            if len(raw) > 8192:
                raise AssertionError("Oversized packet")

            packet = json.loads(raw.decode("utf-8"))

            self.packets.append(packet)

    def pump(self):

        super().pump()
        self.drain_routes()

    def upload_original_scenario(self):

        frame = LocalCoordinateFrame(*ORIGIN)

        points = [
            ORIGIN,
            frame.local_to_gps(0.0, 15.0),
            frame.local_to_gps(10.0, 60.0),
        ]

        encoded = [
            (
                round(lat * 1e7) / 1e7,
                round(lon * 1e7) / 1e7,
            )
            for lat, lon in points
        ]

        self.client.mav.mission_count_send(
            42, 1, len(points), 0
        )

        for seq, (lat, lon) in enumerate(points):

            request = self.receive(
                "MISSION_REQUEST_INT"
            )

            check(
                request.seq == seq,
                f"Original scenario item {seq} requested",
            )

            self.client.mav.mission_item_int_send(
                42, 1, seq, 5,
                M.MAV_CMD_NAV_WAYPOINT,
                0, 1,
                0, 0, 0, 0,
                round(lat * 1e7),
                round(lon * 1e7),
                0, 0,
            )

        ack = self.receive("MISSION_ACK")

        check(
            ack.type == M.MAV_MISSION_ACCEPTED,
            "Original numerical mission accepted",
        )

        self.wait(
            lambda: self.service.ready,
            "Mission readiness",
            timeout=180.0,
        )

        config = self.coordinator.upload.config

        check(
            tuple(config.waypoints)
            == tuple(encoded[1:]),
            "Original F3.4F3 geometry reconstructed",
        )

        check(
            config.origin == ORIGIN,
            "Original vessel origin preserved",
        )

        check(
            config.initial_soc == 80.0,
            "Original initial SOC preserved",
        )

        check(
            config.deadline_s == 300.0,
            "Original deadline preserved",
        )

        save("scenario.json", {
            "origin": ORIGIN,
            "encoded_points": encoded,
            "local_targets": config.local_targets(),
            "configuration": vars(config)
                if hasattr(config, "__dict__")
                else repr(config),
        })

    def cleanup(self):

        try:

            super().cleanup()

            if self.route_socket.fileno() != -1:
                self.drain_routes()

        finally:

            try:

                self.publisher.close()

                if self.route_socket.fileno() != -1:
                    self.drain_routes()

            finally:

                self.route_socket.close()


def run():

    rig = RouteNumericalRig()

    final = None
    final_diagnostics = None
    start_wall = None
    mission_wall_seconds = None

    try:

        print("\nEXPERIMENT 1 | Numerical preparation")

        rig.phase = "PREPARATION"

        rig.upload_original_scenario()

        check(
            rig.coordinator.status == "READY",
            "Actual numerical mission READY",
        )

        check(
            len(rig.preparation_children) > 0,
            "Numerical preparation process observed",
        )

        check(
            all(not p["route"] for p in rig.packets),
            "No active route during preparation",
        )

        save(
            "prepared_state.json",
            rig.coordinator.get_state(),
        )

        print("\nEXPERIMENT 2 | Actual MAVLink START")

        rig.authorize()

        rig.phase = "EXECUTION"

        start_wall = time.monotonic()

        rig.complete(base.START, 0, "RUNNING")

        check(
            rig.handler.armed,
            "Actual mission authorized",
        )

        print("\nEXPERIMENT 3 | Numerical navigation")

        previous_time = -1.0
        previous_activations = 0
        next_probe = start_wall
        next_report = start_wall

        probe_latencies = []

        while True:

            rig.pump()

            now = time.monotonic()

            if now - start_wall > 360.0:

                raise TimeoutError(
                    "Numerical mission exceeded "
                    "360-second observation budget"
                )

            state = rig.coordinator.get_state()

            status = state.get("status")

            if status in ("FAILED", "ERROR", "ABORTED"):

                save("failed_state.json", state)

                raise RuntimeError(
                    f"Unexpected numerical status {status}"
                )

            if "vessel" in state:

                t = state["time_s"]

                activations = state["route_activations"]

                if t < previous_time:

                    raise AssertionError(
                        "Numerical time moved backwards"
                    )

                if activations < previous_activations:

                    raise AssertionError(
                        "Activation counter moved backwards"
                    )

                if (
                    t != previous_time
                    or activations != previous_activations
                    or status == "SUCCESS"
                ):

                    rig.trajectory.append({
                        "wall_time": now,
                        "state": deepcopy(state),
                    })

                    previous_time = t

                if activations > previous_activations:

                    rig.activation_snapshots.append(
                        deepcopy(state)
                    )

                    print(
                        "ACTIVATION OBSERVED | "
                        f"time={t:.2f}s | "
                        f"count={activations}",
                        flush=True,
                    )

                    previous_activations = activations

            if status == "SUCCESS":

                final = deepcopy(state)

                mission_wall_seconds = (
                    time.monotonic() - start_wall
                )

                break

            if now >= next_probe:

                probe_start = time.monotonic()

                rig.client.mav.mission_request_list_send(
                    42, 1, 0
                )

                reply = rig.receive("MISSION_COUNT")

                if reply.count != 3:

                    raise AssertionError(
                        "Mission download count changed"
                    )

                probe_latencies.append(
                    (time.monotonic() - probe_start) * 1000
                )

                next_probe = now + 0.5

            if now >= next_report:

                print(
                    "NUMERICAL | "
                    f"status={status} | "
                    f"time={state.get('time_s')} | "
                    f"energy={state.get('energy_wh')} | "
                    f"activations="
                    f"{state.get('route_activations')} | "
                    f"packets={len(rig.packets)}",
                    flush=True,
                )

                next_report = now + 5.0

            time.sleep(0.002)

        print("\nEXPERIMENT 4 | Mission completion")

        check(
            final["status"] == "SUCCESS",
            "Actual numerical mission completed",
        )

        check(
            final["waypoint_index"]
            == final["waypoint_count"] == 2,
            "Both mandatory waypoints reached",
        )

        check(
            final["time_s"] <= 300.0,
            "Numerical deadline satisfied",
        )

        check(
            math.isfinite(final["energy_wh"]),
            "Final battery energy finite",
        )

        check(
            0 <= final["soc_percent"] <= 100,
            "Final battery SOC physically bounded",
        )

        check(
            len(probe_latencies) > 0,
            "Concurrent MAVLink mission probes received",
        )

        save("udp_probe_latencies.json", probe_latencies)

        print("\nEXPERIMENT 5 | Terminal route clearing")

        deadline = time.monotonic() + 2.0

        while time.monotonic() < deadline:

            rig.pump()
            time.sleep(0.005)

        check(
            any(
                p["status"] == "SUCCESS"
                and not p["route"]
                for p in rig.packets
            ),
            "SUCCESS route clear received",
        )

        check(
            not rig.handler.armed,
            "Mission automatically disarmed",
        )

        final_diagnostics = deepcopy(
            rig.coordinator.get_diagnostics()
        )

        save("final_state.json", final)

        save(
            "final_diagnostics.json",
            final_diagnostics,
        )

        save(
            "pre_shutdown_service_diagnostics.json",
            rig.service.get_diagnostics(),
        )

    finally:

        save("trajectory.json", rig.trajectory)

        save(
            "activation_snapshots.json",
            rig.activation_snapshots,
        )

        try:

            rig.cleanup()

        finally:

            save("route_packets.json", rig.packets)

            save(
                "publication_records.json",
                rig.transport.records,
            )

            save(
                "publisher_diagnostics.json",
                rig.publisher.get_diagnostics(),
            )

            save(
                "shutdown_diagnostics.json",
                rig.service.get_diagnostics(),
            )

    print("\nEXPERIMENT 6 | Packet integrity and cleanup")

    packets = rig.packets

    check(
        len(packets) > 0,
        "Genuine route packets received",
    )

    check(
        [p["sequence"] for p in packets]
        == list(range(1, len(packets) + 1)),
        "Contiguous route UDP packet sequences",
    )

    check(
        len({p["session_id"] for p in packets}) == 1,
        "Single route transmitter session",
    )

    check(
        all(
            p["version"] == 1
            and p["type"] == "SAILWINT_MPC_ROUTE"
            and p["simulation_only"] is True
            for p in packets
        ),
        "Route protocol compatibility preserved",
    )

    check(
        packets[-1]["status"] == "IDLE"
        and packets[-1]["route"] == [],
        "Final transmitter clear received",
    )

    check(
        rig.publisher.closed,
        "Publisher closed",
    )

    check(
        rig.transmitter.socket.fileno() == -1,
        "Route transmitter socket released",
    )

    check(
        rig.route_socket.fileno() == -1,
        "Independent route receiver released",
    )

    check(
        not (
            (rig.preparation_children | rig.execution_children)
            & child_pids()
        ),
        "Observed numerical child processes released",
    )

    print("\nEXPERIMENT 7 | Actual accepted route propagation")

    packet_by_sequence = {
        p["sequence"]: p for p in packets
    }

    visible_records = 0
    activation_packets = []

    for record in rig.transport.records:

        packet = packet_by_sequence[record["sequence"]]

        if not packet["route"]:
            continue

        context = record["context"]
        snapshot = context["snapshot"]

        frame = LocalCoordinateFrame(
            *context["origin"]
        )

        expected = [
            (
                snapshot["vessel"]["x"],
                snapshot["vessel"]["y"],
            ),
            *snapshot["remaining_route"],
        ]

        if len(expected) != len(packet["route"]):

            raise AssertionError(
                "Published route point count differs "
                "from accepted numerical snapshot"
            )

        for point, xy in zip(packet["route"], expected):

            reconstructed = frame.gps_to_local(
                point["latitude"],
                point["longitude"],
            )

            if math.dist(reconstructed, xy) >= 1e-6:

                raise AssertionError(
                    "Published geographic route differs "
                    "from accepted numerical geometry"
                )

        visible_records += 1

        if snapshot["route_activations"] > 0:

            activation_packets.append({
                "sequence": packet["sequence"],
                "time_s": snapshot["time_s"],
                "route_activations":
                    snapshot["route_activations"],
                "mission_version":
                    snapshot["mission_version"],
                "route": packet["route"],
                "remaining_route":
                    snapshot["remaining_route"],
            })

    check(
        visible_records > 0,
        "Actual numerical route geometry received",
    )

    check(
        all(
            p["status"] in ("RUNNING", "PAUSED")
            for p in packets
            if p["route"]
        ),
        "Only active lifecycle states display routes",
    )

    actual_activations = final["route_activations"]

    activation_verified = bool(
        actual_activations > 0
        and activation_packets
    )

    if actual_activations > 0:

        check(
            activation_verified,
            "Genuine accepted MPC activation propagated "
            "to geographic UDP receiver",
        )

        outcome = "ACTIVATION_OBSERVED"

    else:

        outcome = "NO_ACTIVATION_OBSERVED"

        print(
            "REVIEW | Mission completed but optimizer "
            "did not activate a new route",
            flush=True,
        )

    save(
        "accepted_activation_packets.json",
        activation_packets,
    )

    summary = {
        "stage": "F5.7B1",
        "outcome": outcome,
        "experiment_groups": 7,
        "targeted_assertions": checks,
        "inherited_assertions": base.checks,
        "actual_numerical_execution": True,
        "genuine_mavlink_udp": True,
        "genuine_route_udp": True,
        "actual_qgc_tested": False,
        "mission_status": final["status"],
        "numerical_duration_s": final["time_s"],
        "mission_wall_seconds": mission_wall_seconds,
        "final_energy_wh": final["energy_wh"],
        "battery_gain_wh": final["battery_gain_wh"],
        "final_soc_percent": final["soc_percent"],
        "route_activations": actual_activations,
        "activation_verified": activation_verified,
        "activation_packets": len(activation_packets),
        "route_packets": len(packets),
        "visible_geometry_records": visible_records,
        "trajectory_samples": len(rig.trajectory),
        "mean_service_step_ms":
            sum(rig.step_times) / len(rig.step_times),
        "maximum_service_step_ms":
            max(rig.step_times),
    }

    save("numerical_route_metrics.json", summary)

    print("\n========== NUMERICAL METRICS ==========")
    print(json.dumps(summary, indent=2))

    print(
        f"\nTARGETED PASSED: {checks} / {checks}"
    )


if __name__ == "__main__":
    run()
