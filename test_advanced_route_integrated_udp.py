"""Integrated route publication over genuine localhost UDP."""

import json
import math
import os
import socket
import time

from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

from advanced_qgc_communication import AdvancedCommunication
from advanced_route_publisher import AdvancedRoutePublisher
from mpc_route_transmitter import MPCRouteTransmitter
from coordinate_transform import LocalCoordinateFrame


passed = 0
groups = 0
packets = []
latencies = []
step_times = []


def check(condition, label):

    global passed

    if not condition:
        raise AssertionError(label)

    passed += 1
    print(f"PASS | {label}", flush=True)


def group(label):

    global groups

    groups += 1
    print(f"\nEXPERIMENT {groups} | {label}")


class Clock:

    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class Connection:

    def __init__(self):
        self.closed = False

    def recv_match(self, blocking=False):
        return None

    def close(self):
        self.closed = True


class Receiver:

    receiving = False

    def tick(self):
        return False

    def handle_message(self, message):
        return False


class Coordinator:

    def __init__(self):

        self.generation = 7
        self.backend_generation = 7
        self.status = "RUNNING"

        self.upload = SimpleNamespace(
            config=SimpleNamespace(
                origin=(54.18, 12.09),
            ),
        )

        self.state = {
            "simulation_only": True,
            "status": "RUNNING",
            "mission_version": 1,
            "route_activations": 0,
            "waypoint_index": 0,
            "waypoint_count": 2,
            "time_s": 0.0,
            "vessel": {"x": 0.0, "y": 0.0},
            "remaining_route": [
                [0.0, 16.67923899614521],
                [9.761370407503621, 61.15720965441862],
            ],
        }

        self.close_requested = False
        self.ticks = 0

    def tick(self):

        self.ticks += 1

        if self.close_requested:
            self.status = "CLOSED"

        return self.status

    def get_state(self):
        return deepcopy(self.state)

    def close(self):
        self.close_requested = True


class FaultInjectingTransport:

    def __init__(self, real):

        self.real = real
        self.fail_next = False
        self.raise_next = False
        self.fail_close = False

        self.injected_failures = 0
        self.injected_exceptions = 0
        self.close_attempts = 0

    def publish(self, state, frame):

        if self.raise_next:

            self.raise_next = False
            self.injected_exceptions += 1

            raise OSError("Injected publication exception")

        if self.fail_next:

            self.fail_next = False
            self.injected_failures += 1

            return False

        return self.real.publish(state, frame)

    def close(self):

        self.close_attempts += 1

        if self.fail_close:

            self.fail_close = False

            raise OSError("Injected closure exception")

        self.real.close()


clock = Clock()

udp = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM,
)

udp.bind(("127.0.0.1", 0))
udp.settimeout(1.0)

real = MPCRouteTransmitter(
    port=udp.getsockname()[1],
)

transport = FaultInjectingTransport(real)

publisher = AdvancedRoutePublisher(
    clock=clock,
    interval=0.5,
    transmitter=transport,
)

connection = Connection()
coordinator = Coordinator()

service = AdvancedCommunication(
    connection,
    Receiver(),
    coordinator,
    route_publisher=publisher,
)

initial_state = deepcopy(coordinator.state)
initial_origin = coordinator.upload.config.origin


def receive():

    raw, address = udp.recvfrom(65535)

    packet = json.loads(raw.decode("utf-8"))

    check(address[0] == "127.0.0.1", "Loopback sender")

    check(len(raw) <= 8192, "Packet size bounded")

    check(packet["version"] == 1, "Protocol v1 preserved")

    check(
        packet["type"] == "SAILWINT_MPC_ROUTE",
        "Message type preserved",
    )

    check(
        packet["simulation_only"] is True,
        "Simulation-only packet",
    )

    check(
        packet["sequence"] == len(packets) + 1,
        "Contiguous packet sequence",
    )

    if packets:

        check(
            packet["session_id"] == packets[0]["session_id"],
            "Transmitter session preserved",
        )

    for point in packet["route"]:

        lat = point["latitude"]
        lon = point["longitude"]

        check(
            math.isfinite(lat) and -90 <= lat <= 90,
            "Valid geographic latitude",
        )

        check(
            math.isfinite(lon) and -180 <= lon <= 180,
            "Valid geographic longitude",
        )

    packets.append(packet)

    return packet


def quiet():

    udp.settimeout(0.10)

    try:
        udp.recvfrom(65535)

    except socket.timeout:
        check(True, "No unexpected route packet")

    else:
        raise AssertionError("Unexpected UDP packet")

    finally:
        udp.settimeout(1.0)


def step(expected=None):

    before = deepcopy(coordinator.state)

    started = time.perf_counter()

    result = service.step()

    step_times.append(
        (time.perf_counter() - started) * 1000
    )

    if expected is not None:

        check(
            result == expected,
            f"Service status {expected}",
        )

    check(
        coordinator.state == before,
        "Numerical snapshot unchanged",
    )

    return result


def publish(expected_status):

    started = time.perf_counter()

    step()

    packet = receive()

    latencies.append(
        (time.perf_counter() - started) * 1000
    )

    check(
        packet["status"] == expected_status,
        f"Packet status {expected_status}",
    )

    return packet


def geometry(packet, origin, expected):

    check(
        len(packet["route"]) == len(expected),
        "Expected geographic route length",
    )

    frame = LocalCoordinateFrame(*origin)

    for point, xy_expected in zip(
        packet["route"],
        expected,
    ):

        xy = frame.gps_to_local(
            point["latitude"],
            point["longitude"],
        )

        error = math.hypot(
            xy[0] - xy_expected[0],
            xy[1] - xy_expected[1],
        )

        check(
            error < 1e-6,
            "Geographic round-trip error below 1 micrometre",
        )


try:

    group("Initial integrated publication")

    first = publish("RUNNING")

    geometry(
        first,
        initial_origin,
        [
            (0.0, 0.0),
            *initial_state["remaining_route"],
        ],
    )

    check(
        not real.socket.getblocking(),
        "Route transmitter is non-blocking",
    )

    check(
        service.get_diagnostics()["route_publisher_enabled"],
        "Publisher enabled in actual service",
    )


    group("Integrated publication rate limiting")

    for i in range(1, 5):

        clock.advance(0.1)

        coordinator.state["time_s"] = i * 0.1
        coordinator.state["vessel"]["y"] = i * 0.1

        step("RUNNING")

        check(
            service.route_last_result == "SUPPRESSED",
            "Ordinary movement rate-limited",
        )

        quiet()

    clock.advance(0.11)

    coordinator.state["time_s"] = 0.5
    coordinator.state["vessel"]["y"] = 0.5

    moved = publish("RUNNING")

    check(
        moved["route"] != first["route"],
        "Updated vessel position transmitted",
    )


    group("Accepted route activation")

    coordinator.state["mission_version"] = 2
    coordinator.state["route_activations"] = 1

    coordinator.state["remaining_route"].insert(
        1,
        [4.0, 30.0],
    )

    activated = publish("RUNNING")

    check(
        len(activated["route"]) == 4,
        "Accepted intermediate waypoint transmitted",
    )

    check(
        activated["route"][-1] == first["route"][-1],
        "Mandatory final destination preserved",
    )

    geometry(
        activated,
        initial_origin,
        [
            (0.0, 0.5),
            *coordinator.state["remaining_route"],
        ],
    )


    group("Pending candidate exclusion")

    coordinator.state["candidate_pending"] = True

    coordinator.state["candidate_route"] = [
        [999.0, 999.0],
    ]

    step("RUNNING")
    quiet()

    clock.advance(0.51)

    pending = publish("RUNNING")

    check(
        pending["route"] == activated["route"],
        "Unaccepted candidate excluded",
    )

    coordinator.state["candidate_pending"] = False


    group("PAUSE and RESUME")

    coordinator.status = "PAUSED"
    coordinator.state["status"] = "PAUSED"

    paused = publish("PAUSED")

    check(
        paused["route"] == activated["route"],
        "PAUSE preserves accepted route",
    )

    coordinator.status = "RUNNING"
    coordinator.state["status"] = "RUNNING"

    resumed = publish("RUNNING")

    check(
        resumed["route"] == paused["route"],
        "RESUME preserves accepted route",
    )


    group("Publication failure isolation")

    coordinator.state["mission_version"] = 3

    transport.fail_next = True

    step("RUNNING")

    check(
        service.route_last_result == "FAILED",
        "Failed publication recorded",
    )

    check(
        not service.closing,
        "Numerical service not stopped",
    )

    quiet()

    recovered = publish("RUNNING")

    check(
        recovered["route"] == resumed["route"],
        "Successful retry preserves geometry",
    )

    coordinator.state["mission_version"] = 4

    transport.raise_next = True

    step("RUNNING")

    check(
        service.route_last_result == "FAILED",
        "Transport exception contained",
    )

    quiet()

    recovered = publish("RUNNING")

    check(
        recovered["route"] == resumed["route"],
        "Recovery after transport exception",
    )


    group("Terminal clearing failure and stale replay")

    coordinator.status = "ABORTED"

    # Intentionally retain the old RUNNING backend snapshot.

    transport.fail_next = True

    step("ABORTED")

    check(
        publisher.pending_terminal_clear,
        "Failed terminal clear remains pending",
    )

    quiet()

    cleared = publish("ABORTED")

    check(
        cleared["route"] == [],
        "Terminal retry clears displayed route",
    )

    coordinator.status = "RUNNING"

    step("RUNNING")

    replay_clear = receive()

    check(
        replay_clear["route"] == [],
        "Same-generation resurrection prevented",
    )

    check(
        replay_clear["status"] == "IDLE",
        "Communication terminal latch overrides stale state",
    )


    group("Failed mission replacement boundary")

    coordinator.generation = 8

    # Backend still belongs to generation 7.

    transport.fail_next = True

    step("RUNNING")

    check(
        publisher.highest_generation == 8,
        "New generation observed despite failed clear",
    )

    check(
        publisher.generation == 7,
        "Committed generation unchanged after failure",
    )

    quiet()

    step("RUNNING")

    boundary = receive()
    replacing = receive()

    check(
        boundary["route"] == [],
        "Old generation boundary cleared",
    )

    check(
        replacing["status"] == "REPLACING",
        "Replacement status transmitted",
    )

    check(
        replacing["route"] == [],
        "Old backend geometry excluded",
    )


    group("New mission origin isolation")

    coordinator.backend_generation = 8

    coordinator.upload.config.origin = (
        54.20,
        12.10,
    )

    coordinator.state = deepcopy(initial_state)

    replacement = publish("RUNNING")

    geometry(
        replacement,
        coordinator.upload.config.origin,
        [
            (0.0, 0.0),
            *initial_state["remaining_route"],
        ],
    )

    check(
        replacement["route"] != first["route"],
        "New mission uses new geographic origin",
    )

    check(
        publisher.terminal_generation is None,
        "New mission resets terminal latch",
    )


    group("Inconsistent cached lifecycle")

    coordinator.status = "PAUSED"

    # Cached numerical status is still RUNNING.

    inconsistent = publish("IDLE")

    check(
        inconsistent["route"] == [],
        "Inconsistent lifecycle geometry hidden",
    )

    coordinator.state["status"] = "PAUSED"

    consistent = publish("PAUSED")

    check(
        consistent["route"] == replacement["route"],
        "Coherent paused state restores accepted route",
    )


    group("Successful mission completion")

    coordinator.status = "SUCCESS"
    coordinator.state["status"] = "SUCCESS"

    completed = publish("SUCCESS")

    check(
        completed["route"] == [],
        "SUCCESS clears route",
    )

    clock.advance(0.51)

    refresh = publish("SUCCESS")

    check(
        refresh["route"] == [],
        "Terminal clear periodically refreshed",
    )


    group("Automatic service shutdown closure retry")

    transport.fail_close = True

    errors_before = service.route_errors

    service.request_shutdown()

    check(
        transport.close_attempts == 1,
        "First closure attempt executed",
    )

    check(
        not publisher.closed,
        "Failed closure not marked successful",
    )

    check(
        service.route_errors == errors_before + 1,
        "Closure exception recorded by service",
    )

    check(
        coordinator.close_requested,
        "Backend shutdown continues",
    )

    quiet()

    step("CLOSED")

    shutdown = receive()

    check(
        shutdown["route"] == [],
        "Shutdown clear received",
    )

    check(
        shutdown["status"] == "CLOSING",
        "Service publishes CLOSING before transport closure",
    )

    final_clear = receive()

    check(
        final_clear["status"] == "IDLE",
        "Transmitter publishes final IDLE clear",
    )

    check(
        final_clear["route"] == [],
        "Final transmitter clearing packet is empty",
    )

    check(
        final_clear["sequence"] == shutdown["sequence"] + 1,
        "Shutdown clearing packets are sequential",
    )

    check(
        transport.close_attempts == 2,
        "Service automatically retries closure",
    )

    check(publisher.closed, "Publisher closed")

    check(real.closed, "UDP transmitter closed")

    check(
        real.socket.fileno() == -1,
        "UDP socket released",
    )

    check(service.closed, "Communication service closed")

    check(connection.closed, "Communication connection closed")

    check(
        service.get_diagnostics()["route_publisher_closed"],
        "Publisher closure confirmed in service diagnostics",
    )

    check(service.shutdown(), "Repeated shutdown succeeds")

    check(
        transport.close_attempts == 2,
        "Successful closure remains idempotent",
    )

    quiet()


    group("Final packet and diagnostic accounting")

    diagnostics = publisher.get_diagnostics()

    check(
        diagnostics["attempts"]
        == diagnostics["published"] + diagnostics["failures"],
        "Publication accounting invariant",
    )

    check(
        diagnostics["published"] + 1 == len(packets),
        "Publisher sends plus transmitter final clear match packets",
    )

    check(
        packets[-2]["status"] == "CLOSING",
        "Penultimate packet belongs to service shutdown",
    )

    check(
        packets[-1]["status"] == "IDLE",
        "Final packet belongs to transmitter closure",
    )

    check(
        packets[-2]["route"] == [],
        "Service shutdown packet contains no active route",
    )

    check(
        real.sequence == len(packets),
        "Transmitter sequence matches all received packets",
    )

    check(
        transport.injected_failures == 3,
        "Three injected false-return failures",
    )

    check(
        transport.injected_exceptions == 1,
        "One injected publication exception",
    )

    check(
        diagnostics["failures"] == 4,
        "All four publication failures counted",
    )

    check(
        diagnostics["transport_exceptions"] == 1,
        "Transport exception accounted for",
    )

    check(
        packets[-1]["route"] == [],
        "Final displayed route is empty",
    )

    udp.close()

    check(
        udp.fileno() == -1,
        "Independent receiver released",
    )

    check(groups == 13, "All thirteen experiment groups executed")

finally:

    try:
        publisher.close()

    finally:
        udp.close()


summary = {
    "stage": "F5.6A",
    "experiment_groups": groups,
    "passed_assertions": passed,
    "packets_received": len(packets),
    "nominal_publication_hz": 2.0,
    "mean_publish_receive_ms": sum(latencies) / len(latencies),
    "maximum_publish_receive_ms": max(latencies),
    "mean_service_step_ms": sum(step_times) / len(step_times),
    "maximum_service_step_ms": max(step_times),
    "publisher_diagnostics": publisher.get_diagnostics(),
    "service_diagnostics": service.get_diagnostics(),
    "injected_send_failures": transport.injected_failures,
    "injected_send_exceptions": transport.injected_exceptions,
    "closure_attempts": transport.close_attempts,
    "controlled_coordinator": True,
    "genuine_route_udp": True,
    "actual_mavlink_udp": False,
    "actual_mpc_activation": False,
    "actual_qgc_tested": False,
}

output = Path(
    os.environ["SAILWINT_INTEGRATED_ROUTE_EVIDENCE"]
)

(output / "integrated_udp_metrics.json").write_text(
    json.dumps(summary, indent=2),
    encoding="utf-8",
)

(output / "integrated_route_packets.json").write_text(
    json.dumps(packets, indent=2),
    encoding="utf-8",
)

print("\n========== INTEGRATED UDP METRICS ==========")
print(json.dumps(summary, indent=2))

print(f"\nEXPERIMENT GROUPS: {groups} / 13")
print(f"PASSED: {passed} / {passed}")
