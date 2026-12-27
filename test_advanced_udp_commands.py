import os

os.environ["MAVLINK20"] = "1"

import time
import socket
import threading
import multiprocessing as mp

import psutil

from pymavlink import mavutil

from advanced_mission_protocol import AdvancedMissionReceiver
from advanced_mavlink_commands import AdvancedMAVLinkCommands
from advanced_qgc_communication import AdvancedCommunication
from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_replacement import MissionReplacementCoordinator

from test_advanced_mavlink_udp import settings
from test_advanced_priority_abort_integration import Adapter, Gate


M = mavutil.mavlink

ARM = M.MAV_CMD_COMPONENT_ARM_DISARM
START = M.MAV_CMD_MISSION_START
PAUSE = M.MAV_CMD_DO_PAUSE_CONTINUE
ABORT = M.MAV_CMD_DO_FLIGHTTERMINATION

ACCEPTED = M.MAV_RESULT_ACCEPTED
DENIED = M.MAV_RESULT_DENIED
FAILED = M.MAV_RESULT_FAILED
PROGRESS = M.MAV_RESULT_IN_PROGRESS

checks = 0
groups = 0


def check(condition, label):
    global checks

    if not condition:
        print("FAIL |", label, flush=True)
        raise AssertionError(label)

    checks += 1
    print("PASS |", label, flush=True)


def group(label):
    global groups

    groups += 1

    print("\n" + "=" * 70)
    print("EXPERIMENT", groups, "|", label)
    print("=" * 70)


def resources():

    return {
        "sockets": {
            (str(c.laddr), str(c.raddr), c.status)
            for c in psutil.Process().net_connections(
                kind="inet"
            )
        },
        "threads": {
            t.ident for t in threading.enumerate()
        },
        "children": {
            p.pid for p in mp.active_children()
        },
    }


class UDPRig:

    def __init__(self):

        self.server = None
        self.client = None
        self.foreign = None
        self.service = None

        self.inbox = []
        self.foreign_inbox = []
        self.received_acks = []
        self.discarded_acks = []

        self.adapter = Adapter()

        try:

            self.server = mavutil.mavlink_connection(
                "udpin:127.0.0.1:0",
                source_system=42,
                source_component=1,
            )

            self.client = mavutil.mavlink_connection(
                "udpin:127.0.0.1:0",
                source_system=255,
                source_component=190,
            )

            self.foreign = mavutil.mavlink_connection(
                "udpin:127.0.0.1:0",
                source_system=254,
                source_component=191,
            )

            self.server_address = (
                self.server.port.getsockname()
            )

            for client in (self.client, self.foreign):

                client.clients.add(
                    self.server_address
                )

                client.clients_last_alive[
                    self.server_address
                ] = time.time()

            self.dispatcher = AdvancedQGCDispatcher(
                factory=lambda: self.adapter,
                command_timeout=2.0,
            )

            self.coordinator = (
                MissionReplacementCoordinator(
                    self.dispatcher
                )
            )

            self.receiver = AdvancedMissionReceiver(
                self.server,
                self.coordinator,
                settings,
                M,
                upload_timeout=2.0,
            )

            self.handler = AdvancedMAVLinkCommands(
                self.server,
                self.receiver,
                self.coordinator,
                M,
                enable_termination=True,
            )

            self.service = AdvancedCommunication(
                self.server,
                self.receiver,
                self.coordinator,
                command_handler=self.handler,
            )

        except BaseException:

            for endpoint in (
                self.server,
                self.client,
                self.foreign,
            ):

                if endpoint is not None:
                    endpoint.close()

            raise

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.cleanup()
        return False

    def drain(self):

        for endpoint, inbox, owner in (
            (self.client, self.inbox, (255, 190)),
            (
                self.foreign,
                self.foreign_inbox,
                (254, 191),
            ),
        ):

            for _ in range(128):

                message = endpoint.recv_match(
                    blocking=False
                )

                if message is None:
                    break

                kind = message.get_type()

                if kind == "BAD_DATA":

                    raise AssertionError(
                        "Invalid MAVLink packet received"
                    )

                if kind == "COMMAND_ACK":

                    target = (
                        message.target_system,
                        message.target_component,
                    )

                    # pymavlink broadcasts UDP datagrams
                    # to learned clients. MAVLink target
                    # fields determine the recipient.

                    if target != owner:
                        continue

                    self.received_acks.append(
                        (
                            owner,
                            message.command,
                            message.result,
                        )
                    )

                inbox.append(message)

    def pump(self):

        if not self.service.closed:
            self.service.step()

        self.drain()

    def wait(self, predicate, label, timeout=5.0):

        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:

            self.pump()

            if predicate():
                return

            time.sleep(.002)

        raise TimeoutError(
            f"{label}: "
            f"{self.service.get_diagnostics()}"
        )

    def receive(self, kind, predicate=None,
                foreign=False, timeout=3.0):

        inbox = (
            self.foreign_inbox
            if foreign else self.inbox
        )

        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:

            self.pump()

            for index, message in enumerate(inbox):

                if message.get_type() != kind:
                    continue

                if (
                    predicate is not None
                    and not predicate(message)
                ):
                    continue

                return inbox.pop(index)

            time.sleep(.002)

        raise TimeoutError(
            f"No matching {kind}: "
            f"{self.service.get_diagnostics()}"
        )

    def send(self, command, p1=0, p2=0,
             confirmation=0, foreign=False,
             target=42):

        endpoint = (
            self.foreign
            if foreign else self.client
        )

        endpoint.mav.command_long_send(
            target,
            1,
            command,
            confirmation,
            p1, p2, 0, 0, 0, 0, 0,
        )

    def ack(self, command, result, foreign=False):

        message = self.receive(
            "COMMAND_ACK",
            lambda m: m.command == command,
            foreign=foreign,
        )

        expected_target = (
            (254, 191) if foreign else (255, 190)
        )

        check(
            message.result == result,
            f"UDP ACK command={command}, result={result}",
        )

        check(
            (
                message.get_srcSystem(),
                message.get_srcComponent(),
            ) == (42, 1),
            "ACK source system/component correct",
        )

        check(
            (
                message.target_system,
                message.target_component,
            ) == expected_target,
            "ACK target system/component correct",
        )

        check(
            message.progress == (
                255 if result == PROGRESS
                else 100 if result == ACCEPTED
                else 0
            ),
            "ACK progress field correct",
        )

        check(
            message.result_param2 == 0,
            "ACK result_param2 correct",
        )

        check(
            message.get_msgbuf()[0] == 0xFD,
            "Genuine MAVLink 2 binary frame",
        )

        return message

    def no_ack(self, command, duration=.08):

        deadline = time.monotonic() + duration

        while time.monotonic() < deadline:

            self.pump()

            for message in self.inbox:

                if (
                    message.get_type() == "COMMAND_ACK"
                    and message.command == command
                ):

                    raise AssertionError(
                        "Unexpected COMMAND_ACK"
                    )

            time.sleep(.002)

        check(True, "No unexpected ACK in observation window")

    def upload(self, offset=0.0):

        points = [
            (54.18, 12.09),
            (54.18015 + offset, 12.09),
            (54.18055 + offset, 12.09015),
        ]

        generation = self.coordinator.generation

        started = time.monotonic()

        self.client.mav.mission_count_send(
            42, 1, len(points), 0
        )

        for seq, point in enumerate(points):

            request = self.receive(
                "MISSION_REQUEST_INT"
            )

            check(
                request.seq == seq,
                f"Requested mission item {seq}",
            )

            check(
                (
                    request.target_system,
                    request.target_component,
                ) == (255, 190),
                "Mission request recipient correct",
            )

            self.client.mav.mission_item_int_send(
                42, 1, seq, 5,
                M.MAV_CMD_NAV_WAYPOINT,
                0, 1,
                0, 0, 0, 0,
                round(point[0] * 1e7),
                round(point[1] * 1e7),
                0, 0,
            )

        message = self.receive("MISSION_ACK")

        check(
            message.type == M.MAV_MISSION_ACCEPTED,
            "Mission upload accepted over UDP",
        )

        check(
            (
                message.target_system,
                message.target_component,
            ) == (255, 190),
            "Mission ACK recipient correct",
        )

        check(
            self.coordinator.generation == generation + 1,
            "Exactly one new mission generation",
        )

        check(
            not self.receiver.receiving,
            "Upload transaction released",
        )

        self.wait(
            lambda: self.service.ready,
            "Mission readiness",
        )

        check(
            self.coordinator.backend_generation
            == self.coordinator.generation,
            "Backend generation synchronized",
        )

        check(
            len(
                self.coordinator.upload.config.waypoints
            ) == 2,
            "Two mandatory waypoints retained",
        )

        check(
            not self.handler.armed,
            "New mission initially unauthorized",
        )

        print(
            "UPLOAD TO READY S:",
            time.monotonic() - started,
        )

    def authorize(self):

        self.send(ARM, 1)
        self.ack(ARM, ACCEPTED)

        check(
            self.handler.armed,
            "Current mission authorized",
        )

    def gate(self, name, accepted=True):

        gate = Gate(accepted=accepted)

        self.adapter.gates[name] = gate

        return gate

    def complete(self, command, p1, state):

        self.send(command, p1)

        self.ack(command, PROGRESS)
        self.ack(command, ACCEPTED)

        self.wait(
            lambda: (
                self.coordinator.status == state
                and self.handler.pending_count == 0
            ),
            "Confirmed command state " + state,
        )

        check(
            self.coordinator.get_state()["status"] == state,
            "Backend snapshot agrees with coordinator",
        )

    def cleanup(self):

        for gate in self.adapter.gates.values():
            gate.release.set()

        try:

            if self.service is not None:

                check(
                    self.service.shutdown(
                        timeout=5.0,
                        period=.002,
                    ),
                    "Controlled service shutdown confirmed",
                )

                self.drain()

                check(
                    self.service.closed,
                    "Communication service closed",
                )

                check(
                    self.server.port.fileno() == -1,
                    "Server UDP socket released",
                )

                check(
                    self.coordinator.status == "CLOSED",
                    "Coordinator closed",
                )

                check(
                    self.adapter.status == "CLOSED",
                    "Adapter closed",
                )

                check(
                    not self.dispatcher.busy,
                    "No pending dispatcher operation",
                )

                check(
                    self.handler.pending_count == 0,
                    "No unresolved command transaction",
                )

                check(
                    not self.handler.armed,
                    "Authorization removed",
                )

                check(
                    self.handler.manager.correlation_errors == 0,
                    "No command correlation error",
                )

        finally:

            for endpoint in (
                self.client,
                self.foreign,
            ):

                if endpoint is not None:

                    endpoint.close()

                    check(
                        endpoint.port.fileno() == -1,
                        "Client UDP socket released",
                    )


def main():

    baseline = resources()

    with UDPRig() as r:

        group("A: Genuine independent UDP sockets")

        addresses = [
            endpoint.port.getsockname()
            for endpoint in (
                r.server,
                r.client,
                r.foreign,
            )
        ]

        print("UDP ENDPOINTS:", addresses)

        check(
            len(set(addresses)) == 3,
            "Three independent UDP endpoints",
        )

        check(
            all(a[0] == "127.0.0.1" for a in addresses),
            "All endpoints restricted to localhost",
        )

        check(
            all(a[1] > 0 for a in addresses),
            "All ports dynamically allocated",
        )

        check(
            all(
                isinstance(endpoint.port, socket.socket)
                for endpoint in (
                    r.server,
                    r.client,
                    r.foreign,
                )
            ),
            "All endpoints own real OS sockets",
        )

        check(
            str(M.WIRE_PROTOCOL_VERSION) == "2.0",
            "MAVLink 2 enabled",
        )

        check(
            r.coordinator.status == "IDLE",
            "Coordinator initially idle",
        )

        group("B: Genuine mission upload")

        r.upload()

        check(
            r.coordinator.generation == 1,
            "Initial mission generation is one",
        )

        group("C: Unauthorized START")

        r.send(START)
        r.ack(START, DENIED)

        check(
            r.adapter.calls.count("start") == 0,
            "Unauthorized START never dispatched",
        )

        check(
            r.coordinator.status == "READY",
            "Mission remains ready",
        )

        group("D: ARM and asynchronous START")

        r.authorize()

        gate = r.gate("start")

        started = time.monotonic()

        r.send(START)
        r.ack(START, PROGRESS)

        r.wait(
            gate.entered.is_set,
            "START entered owner thread",
        )

        print(
            "START INTERIM ACK S:",
            time.monotonic() - started,
        )

        check(
            r.handler.pending_count == 1,
            "START remains pending",
        )

        check(
            r.dispatcher.pending_operation == "start",
            "Actual asynchronous START outstanding",
        )

        r.no_ack(START)

        r.send(START, confirmation=1)
        r.ack(START, PROGRESS)

        check(
            r.adapter.calls.count("start") == 1,
            "Pending retry does not execute START twice",
        )

        group("E: Discard final ACK and recover by retry")

        gate.release.set()

        lost = r.ack(START, ACCEPTED)

        # Simulate application-level loss by deliberately
        # discarding the received final acknowledgement.

        r.discarded_acks.append(
            (lost.command, lost.result)
        )

        r.wait(
            lambda: (
                r.coordinator.status == "RUNNING"
                and r.handler.pending_count == 0
            ),
            "START completion",
        )

        r.send(START, confirmation=2)
        r.ack(START, ACCEPTED)

        check(
            r.adapter.calls.count("start") == 1,
            "Completed retry does not redispatch START",
        )

        check(
            r.handler.manager.replay_hits == 1,
            "Completed START replay recorded",
        )

        check(
            len(r.discarded_acks) == 1,
            "One final ACK deliberately discarded",
        )

        group("F: PAUSE and RESUME over UDP")

        r.complete(PAUSE, 0, "PAUSED")

        check(
            r.handler.armed,
            "PAUSE preserves authorization",
        )

        r.complete(PAUSE, 1, "RUNNING")

        check(
            r.handler.armed,
            "RESUME preserves authorization",
        )

        check(
            r.adapter.calls.count("pause") == 1,
            "Exactly one PAUSE executed",
        )

        check(
            r.adapter.calls.count("resume") == 1,
            "Exactly one RESUME executed",
        )

        r.send(PAUSE, 0, confirmation=1)
        r.ack(PAUSE, DENIED)

        check(
            r.adapter.calls.count("pause") == 1,
            "Superseded PAUSE retry cannot execute",
        )

        group("G: Foreign sender and incorrect target")

        r.send(PAUSE, 0, foreign=True)
        r.ack(PAUSE, DENIED, foreign=True)

        r.send(ABORT, 1, foreign=True)
        r.ack(ABORT, DENIED, foreign=True)

        r.send(PAUSE, 0, target=43)
        r.no_ack(PAUSE)

        check(
            r.adapter.calls.count("pause") == 1,
            "Foreign or mistargeted PAUSE never dispatched",
        )

        check(
            r.adapter.calls.count("abort") == 0,
            "Foreign ABORT never dispatched",
        )

        check(
            r.handler.armed,
            "Legitimate authorization preserved",
        )

        check(
            not r.service.closing,
            "Invalid commands do not trigger shutdown",
        )

        group("H: Priority ABORT during failed PAUSE")

        pause_gate = r.gate(
            "pause", accepted=False
        )

        abort_gate = r.gate("abort")

        r.send(PAUSE, 0)
        r.ack(PAUSE, PROGRESS)

        r.wait(
            pause_gate.entered.is_set,
            "PAUSE outstanding",
        )

        r.send(ABORT, 1)
        r.ack(ABORT, PROGRESS)

        check(
            r.handler.pending_count == 2,
            "PAUSE and ABORT transactions pending",
        )

        check(
            r.handler.manager.abort_pending,
            "Priority ABORT registered",
        )

        check(
            r.adapter.calls.count("abort") == 0,
            "ABORT waits for dispatcher ownership",
        )

        pause_gate.release.set()

        r.ack(PAUSE, FAILED)

        r.wait(
            abort_gate.entered.is_set,
            "Priority ABORT dispatched",
        )

        check(
            not r.handler.armed,
            "Rejected PAUSE revokes authorization",
        )

        check(
            not r.service.closing,
            "Pending ABORT prevents premature shutdown",
        )

        r.send(ABORT, 1, confirmation=1)
        r.ack(ABORT, PROGRESS)

        abort_gate.release.set()

        r.ack(ABORT, ACCEPTED)

        r.wait(
            lambda: (
                r.coordinator.status == "ABORTED"
                and r.handler.pending_count == 0
            ),
            "Priority ABORT completion",
        )

        check(
            not r.service.closing,
            "Successful cancellation retains communication",
        )

        check(
            r.service.lifecycle_shutdowns == 0,
            "No spurious lifecycle shutdown",
        )

        group("I: Completed ABORT retransmission")

        r.send(ABORT, 1, confirmation=2)
        r.ack(ABORT, ACCEPTED)

        check(
            r.adapter.calls.count("abort") == 1,
            "Completed ABORT retry never redispatched",
        )

        check(
            r.handler.manager.replay_hits == 2,
            "START and ABORT replay hits recorded",
        )

        group("J: Mission replacement and authorization")

        old_generation = r.coordinator.generation

        r.upload(offset=.00010)

        check(
            r.coordinator.generation == old_generation + 1,
            "Replacement generation advanced",
        )

        r.send(ABORT, 1, confirmation=1)
        r.ack(ABORT, DENIED)

        r.send(START, confirmation=1)
        r.ack(START, DENIED)

        r.send(START)
        r.ack(START, DENIED)

        check(
            r.adapter.calls.count("start") == 1,
            "Old commands cannot start replacement",
        )

        check(
            r.adapter.calls.count("abort") == 1,
            "Old ABORT cannot cancel replacement",
        )

        r.authorize()

        r.send(START, confirmation=1)
        r.ack(START, DENIED)

        check(
            r.adapter.calls.count("start") == 1,
            "Old START retry denied even after rearming",
        )

        r.complete(START, 0, "RUNNING")

        check(
            r.adapter.calls.count("start") == 2,
            "Fresh START executes replacement mission",
        )

        group("K: Active execution failure and shutdown")

        gate = r.gate(
            "pause", accepted=False
        )

        r.send(PAUSE, 0)
        r.ack(PAUSE, PROGRESS)

        r.wait(
            gate.entered.is_set,
            "Final PAUSE outstanding",
        )

        gate.release.set()

        r.ack(PAUSE, FAILED)

        r.wait(
            lambda: r.service.closed,
            "Lifecycle shutdown",
        )

        check(
            r.service.lifecycle_shutdowns == 1,
            "Exactly one lifecycle shutdown",
        )

        check(
            r.service.lifecycle_fault is not None,
            "Lifecycle fault recorded",
        )

        check(
            r.service.command_fault is not None,
            "Command fault recorded",
        )

        check(
            not r.handler.armed,
            "Authorization revoked",
        )

        check(
            r.handler.pending_count == 0,
            "Failed command transaction resolved",
        )

        check(
            r.server.port.fileno() == -1,
            "UDP server closed after final ACK",
        )

        check(
            r.handler.ack_errors == 0,
            "No reported ACK transmission exception",
        )

        check(
            r.handler.acks_sent == len(r.received_acks),
            "Every emitted command ACK observed at recipient",
        )

        check(
            r.handler.manager.submitted
            == r.handler.manager.completed,
            "All submitted commands resolved",
        )

        check(
            r.handler.manager.correlation_errors == 0,
            "No command correlation errors",
        )

        print(
            "FINAL DIAGNOSTICS:",
            r.service.get_diagnostics(),
        )

        print(
            "BACKEND CALLS:",
            r.adapter.calls,
        )

        print(
            "RECEIVED COMMAND ACKS:",
            len(r.received_acks),
        )

    group("L: OS resource cleanup")

    deadline = time.monotonic() + 5.0

    while time.monotonic() < deadline:

        current = resources()

        if current == baseline:
            break

        time.sleep(.02)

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

    check(groups == 12, "All experiment groups executed")

    print("\n========== VALIDATION SUMMARY ==========")
    print(f"EXPERIMENT GROUPS: {groups} / 12")
    print(f"PASSED: {checks} / {checks}")


if __name__ == "__main__":
    main()
