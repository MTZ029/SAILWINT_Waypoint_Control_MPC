"""Simultaneous genuine MAVLink and route UDP validation."""

import json
import math
import os
import socket
import time

from pathlib import Path
from threading import Lock

import test_advanced_udp_commands as base

from test_advanced_priority_abort_integration import Adapter

from advanced_qgc_communication import AdvancedCommunication
from advanced_route_publisher import AdvancedRoutePublisher
from mpc_route_transmitter import MPCRouteTransmitter
from coordinate_transform import LocalCoordinateFrame


check = base.check
group = base.group

ARM = base.ARM
START = base.START
PAUSE = base.PAUSE
ABORT = base.ABORT

ACCEPTED = base.ACCEPTED
DENIED = base.DENIED


class RouteAdapter(Adapter):

    """Controlled physical snapshots, actual command lifecycle."""

    def __init__(self):

        super().__init__()

        self.lock = Lock()
        self.targets = ()
        self.position = (0.0, 0.0)
        self.time_s = 0.0
        self.version = 1
        self.activations = 0
        self.candidate_pending = False

    def prepare(self, config):

        with self.lock:

            self.targets = tuple(config.local_targets())
            self.position = (0.0, 0.0)
            self.time_s = 0.0
            self.version = 1
            self.activations = 0
            self.candidate_pending = False

        return super().prepare(config)

    def advance(self, position, seconds):

        with self.lock:

            if self.status != "RUNNING":
                raise RuntimeError("Adapter is not running")

            self.position = tuple(position)
            self.time_s += seconds

    def activate_route(self):

        with self.lock:

            if self.status != "RUNNING":
                raise RuntimeError("Adapter is not running")

            self.targets = (
                self.targets[0],
                (4.0, 30.0),
                *self.targets[1:],
            )

            self.version += 1
            self.activations += 1

    def get_state(self):

        with self.lock:

            state = super().get_state()

            state.update({
                "mission_version": self.version,
                "route_activations": self.activations,
                "waypoint_index": 0,
                "waypoint_count": 2,
                "time_s": self.time_s,
                "vessel": {
                    "x": self.position[0],
                    "y": self.position[1],
                },
                "remaining_route": list(self.targets),
                "candidate_pending": self.candidate_pending,
            })

            return state


class FaultTransport:

    def __init__(self, real):

        self.real = real
        self.fail_next = False
        self.injected_failures = 0

    def publish(self, state, frame):

        if self.fail_next:

            self.fail_next = False
            self.injected_failures += 1
            return False

        return self.real.publish(state, frame)

    def close(self):
        self.real.close()


class RouteRig(base.UDPRig):

    def __init__(self):

        self.route_socket = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM,
        )

        self.route_socket.bind(("127.0.0.1", 0))
        self.route_socket.setblocking(False)

        self.packets = []
        self.step_times = []

        self.transmitter = MPCRouteTransmitter(
            port=self.route_socket.getsockname()[1],
        )

        self.transport = FaultTransport(self.transmitter)

        self.publisher = AdvancedRoutePublisher(
            interval=0.5,
            transmitter=self.transport,
        )

        try:

            super().__init__()

            # The dispatcher factory references self.adapter.
            # Replace the controlled dependency before its
            # first operation is submitted.

            self.adapter = RouteAdapter()

            # Replace the unused service with an equivalent
            # service that also owns the route publisher.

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

            packet = json.loads(raw.decode("utf-8"))

            check(
                address[0] == "127.0.0.1",
                "Route UDP sender is loopback",
            )

            check(
                len(raw) <= 8192,
                "Route packet size bounded",
            )

            check(
                packet["type"] == "SAILWINT_MPC_ROUTE"
                and packet["version"] == 1
                and packet["simulation_only"] is True,
                "Route protocol compatibility",
            )

            check(
                packet["sequence"] == len(self.packets) + 1,
                "Contiguous route packet sequence",
            )

            if self.packets:

                check(
                    packet["session_id"]
                    == self.packets[0]["session_id"],
                    "Route transmitter session preserved",
                )

            for point in packet["route"]:

                lat = point["latitude"]
                lon = point["longitude"]

                check(
                    math.isfinite(lat)
                    and math.isfinite(lon)
                    and -90 <= lat <= 90
                    and -180 <= lon <= 180,
                    "Valid geographic route point",
                )

            self.packets.append(packet)

    def pump(self):

        if not self.service.closed:

            started = time.perf_counter()

            self.service.step()

            self.step_times.append(
                (time.perf_counter() - started) * 1000
            )

        self.drain()
        self.drain_routes()

    def observe(self, seconds=0.15):

        deadline = time.monotonic() + seconds

        while time.monotonic() < deadline:

            self.pump()
            time.sleep(0.002)

    def wait_route(
        self,
        status,
        *,
        visible,
        after=0,
        predicate=None,
        timeout=5.0,
    ):

        def matches():

            return [
                p for p in self.packets[after:]
                if p["status"] == status
                and bool(p["route"]) == visible
                and (
                    predicate is None
                    or predicate(p)
                )
            ]

        self.wait(
            lambda: bool(matches()),
            f"Route packet {status}",
            timeout=timeout,
        )

        return matches()[-1]

    def geometry(self, packet, position, targets):

        origin = self.coordinator.upload.config.origin

        frame = LocalCoordinateFrame(*origin)

        expected = [position, *targets]

        check(
            len(packet["route"]) == len(expected),
            "Expected route point count",
        )

        for point, xy_expected in zip(
            packet["route"],
            expected,
        ):

            xy = frame.gps_to_local(
                point["latitude"],
                point["longitude"],
            )

            check(
                math.dist(xy, xy_expected) < 1e-6,
                "Geographic route round-trip below 1 micrometre",
            )

    def cleanup(self):

        try:

            super().cleanup()

            self.drain_routes()

            check(
                self.publisher.closed,
                "Route publisher closed",
            )

            check(
                self.transmitter.closed,
                "Route transmitter closed",
            )

            check(
                self.transmitter.socket.fileno() == -1,
                "Route transmitter socket released",
            )

        finally:

            try:
                self.publisher.close()

            finally:
                self.route_socket.close()


def run():

    rig = RouteRig()

    try:

        group("Genuine dual-channel UDP infrastructure")

        rig.observe()

        check(
            not rig.transmitter.socket.getblocking(),
            "Route UDP transmitter non-blocking",
        )

        check(
            rig.service.get_diagnostics()[
                "route_publisher_enabled"
            ],
            "Route publisher enabled",
        )

        check(
            len({
                rig.server.port.getsockname()[1],
                rig.client.port.getsockname()[1],
                rig.foreign.port.getsockname()[1],
                rig.route_socket.getsockname()[1],
            }) == 4,
            "Four distinct UDP receiving endpoints",
        )

        check(
            all(not p["route"] for p in rig.packets),
            "No route before mission upload",
        )


        group("Actual MAVLink mission upload")

        rig.upload()

        rig.observe()

        generation = rig.coordinator.generation

        check(
            rig.coordinator.status == "READY",
            "Actual coordinator READY",
        )

        check(
            all(not p["route"] for p in rig.packets),
            "READY mission has no premature active route",
        )

        check(
            len(rig.adapter.targets) == 2,
            "Controlled adapter received two targets",
        )


        group("ARM authorization without movement")

        rig.authorize()

        rig.observe()

        check(
            rig.adapter.position == (0.0, 0.0),
            "ARM does not move vessel",
        )

        check(
            rig.adapter.time_s == 0.0,
            "ARM does not advance simulation time",
        )

        check(
            all(not p["route"] for p in rig.packets),
            "ARM does not publish an active route",
        )


        group("Actual START command and route publication")

        marker = len(rig.packets)

        rig.complete(START, 0, "RUNNING")

        first = rig.wait_route(
            "RUNNING",
            visible=True,
            after=marker,
        )

        rig.geometry(
            first,
            (0.0, 0.0),
            rig.adapter.targets,
        )

        check(
            rig.handler.armed,
            "Running mission remains authorized",
        )


        group("Controlled movement through actual dispatcher")

        marker = len(rig.packets)

        rig.adapter.advance((0.0, 0.5), 0.5)

        moved = rig.wait_route(
            "RUNNING",
            visible=True,
            after=marker,
            predicate=lambda p: p["time_s"] == 0.5,
        )

        rig.geometry(
            moved,
            (0.0, 0.5),
            rig.adapter.targets,
        )

        check(
            moved["route"] != first["route"],
            "Vessel movement updates route geometry",
        )


        group("Synthetic accepted route activation")

        marker = len(rig.packets)

        rig.adapter.activate_route()

        activated = rig.wait_route(
            "RUNNING",
            visible=True,
            after=marker,
            predicate=lambda p: len(p["route"]) == 4,
        )

        rig.geometry(
            activated,
            (0.0, 0.5),
            rig.adapter.targets,
        )

        check(
            activated["route"][-1] == first["route"][-1],
            "Mandatory final destination preserved",
        )

        check(
            rig.publisher.get_diagnostics()[
                "generation"
            ] == generation,
            "Activation does not replace mission generation",
        )


        group("Foreign client command rejection")

        calls = list(rig.adapter.calls)

        rig.send(PAUSE, 0, foreign=True)
        rig.ack(PAUSE, DENIED, foreign=True)

        rig.send(ABORT, 1, foreign=True)
        rig.ack(ABORT, DENIED, foreign=True)

        rig.observe()

        check(
            rig.coordinator.status == "RUNNING",
            "Foreign commands do not alter mission lifecycle",
        )

        check(
            rig.adapter.calls == calls,
            "Foreign commands do not execute adapter operations",
        )

        check(
            rig.packets[-1]["route"] == activated["route"],
            "Foreign commands do not change accepted route",
        )


        group("Actual PAUSE and RESUME commands")

        marker = len(rig.packets)

        rig.complete(PAUSE, 0, "PAUSED")

        paused = rig.wait_route(
            "PAUSED",
            visible=True,
            after=marker,
        )

        check(
            paused["route"] == activated["route"],
            "PAUSE preserves accepted route",
        )

        rig.observe(0.6)

        check(
            rig.adapter.time_s == 0.5,
            "Paused controlled time remains unchanged",
        )

        marker = len(rig.packets)

        rig.complete(PAUSE, 1, "RUNNING")

        resumed = rig.wait_route(
            "RUNNING",
            visible=True,
            after=marker,
        )

        check(
            resumed["route"] == paused["route"],
            "RESUME preserves accepted route",
        )


        group("Publication failure isolation")

        failures_before = (
            rig.publisher.get_diagnostics()["failures"]
        )

        rig.transport.fail_next = True

        rig.wait(
            lambda: (
                rig.publisher.get_diagnostics()["failures"]
                == failures_before + 1
            ),
            "Injected route publication failure",
        )

        check(
            not rig.service.closing,
            "Visualization failure does not stop service",
        )

        marker = len(rig.packets)

        rig.complete(PAUSE, 0, "PAUSED")

        recovered = rig.wait_route(
            "PAUSED",
            visible=True,
            after=marker,
        )

        check(
            recovered["route"] == resumed["route"],
            "MAVLink PAUSE succeeds after route failure",
        )

        rig.complete(PAUSE, 1, "RUNNING")


        group("Actual ABORT and terminal route clearing")

        marker = len(rig.packets)

        rig.complete(ABORT, 1, "ABORTED")

        cleared = rig.wait_route(
            "ABORTED",
            visible=False,
            after=marker,
        )

        check(
            cleared["route"] == [],
            "ABORT clears displayed route",
        )

        check(
            not rig.handler.armed,
            "ABORT removes mission authorization",
        )

        check(
            rig.publisher.terminal_generation == generation,
            "Terminal generation latched",
        )

        terminal_marker = len(rig.packets)

        rig.observe(0.6)

        check(
            all(
                not p["route"]
                for p in rig.packets[terminal_marker:]
            ),
            "No active route after ABORT",
        )


        group("Command replay and terminal protection")

        marker = len(rig.packets)

        calls = list(rig.adapter.calls)

        rig.send(START, 0, confirmation=1)
        rig.ack(START, DENIED)

        rig.send(START, 0)
        rig.ack(START, DENIED)

        rig.observe(0.6)

        check(
            rig.adapter.calls == calls,
            "Denied START does not execute backend",
        )

        check(
            rig.coordinator.status == "ABORTED",
            "Terminal lifecycle remains unchanged",
        )

        check(
            all(
                not p["route"]
                for p in rig.packets[marker:]
            ),
            "No obsolete route resurrection",
        )


        group("Actual mission replacement and restart")

        marker = len(rig.packets)

        rig.upload(offset=0.0001)

        check(
            rig.coordinator.generation == generation + 1,
            "Replacement advances mission generation",
        )

        check(
            rig.coordinator.status == "READY",
            "Replacement reaches READY",
        )

        check(
            all(
                not p["route"]
                for p in rig.packets[marker:]
            ),
            "Replacement excludes previous route",
        )

        check(
            rig.adapter.activations == 0,
            "Replacement resets controlled activation counter",
        )

        rig.authorize()

        marker = len(rig.packets)

        rig.complete(START, 0, "RUNNING")

        replacement = rig.wait_route(
            "RUNNING",
            visible=True,
            after=marker,
        )

        rig.geometry(
            replacement,
            (0.0, 0.0),
            rig.adapter.targets,
        )

        check(
            replacement["route"][-1]
            != first["route"][-1],
            "Replacement publishes new destination",
        )

        check(
            rig.publisher.terminal_generation is None,
            "New mission resets terminal latch",
        )


        group("Shutdown and final packet accounting")

        rig.cleanup()

        check(
            rig.route_socket.fileno() == -1,
            "Independent route receiver released",
        )

        check(
            rig.packets[-1]["status"] == "IDLE",
            "Final transmitter packet is IDLE",
        )

        check(
            rig.packets[-1]["route"] == [],
            "Final route empty",
        )

        diagnostics = rig.publisher.get_diagnostics()

        check(
            diagnostics["attempts"]
            == diagnostics["published"]
            + diagnostics["failures"],
            "Publication accounting invariant",
        )

        check(
            diagnostics["published"] + 1
            == len(rig.packets),
            "Publisher updates plus final clear match packets",
        )

        check(
            rig.transport.injected_failures == 1,
            "One publication failure injected",
        )

        check(
            diagnostics["failures"] == 1,
            "Injected publication failure accounted for",
        )

        check(
            rig.service.get_diagnostics()["command_fault"]
            is None,
            "No command transport fault",
        )

        check(
            rig.service.get_diagnostics()["lifecycle_fault"]
            is None,
            "No lifecycle fault",
        )

        check(
            base.groups == 13,
            "All thirteen experiment groups executed",
        )

        return rig

    finally:

        if rig.route_socket.fileno() != -1:

            rig.cleanup()


def main():

    output = Path(
        os.environ["SAILWINT_MAVLINK_ROUTE_EVIDENCE"]
    )

    rig = run()

    summary = {
        "stage": "F5.6B2",
        "experiment_groups": base.groups,
        "passed_assertions": base.checks,
        "route_packets": len(rig.packets),
        "mavlink_command_acks": len(rig.received_acks),
        "mean_service_step_ms":
            sum(rig.step_times) / len(rig.step_times),
        "maximum_service_step_ms":
            max(rig.step_times),
        "publisher_diagnostics":
            rig.publisher.get_diagnostics(),
        "service_diagnostics":
            rig.service.get_diagnostics(),
        "controlled_adapter": True,
        "genuine_mavlink_udp": True,
        "genuine_route_udp": True,
        "actual_mpc_activation": False,
        "actual_qgc_tested": False,
        "numerical_simulations": 0,
    }

    (output / "mavlink_route_metrics.json").write_text(
        json.dumps(summary, indent=2),
        encoding="utf-8",
    )

    (output / "route_packets.json").write_text(
        json.dumps(rig.packets, indent=2),
        encoding="utf-8",
    )

    (output / "mavlink_ack_records.json").write_text(
        json.dumps(rig.received_acks, indent=2),
        encoding="utf-8",
    )

    print("\n========== INTEGRATED METRICS ==========")
    print(json.dumps(summary, indent=2))

    print(f"\nEXPERIMENT GROUPS: {base.groups} / 13")
    print(f"PASSED: {base.checks} / {base.checks}")


if __name__ == "__main__":
    main()
