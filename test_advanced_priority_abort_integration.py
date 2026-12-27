import os
os.environ["MAVLINK20"] = "1"

from concurrent.futures import Future
from threading import Event, enumerate as threads
from time import monotonic, sleep

from advanced_qgc_dispatcher import AdvancedQGCDispatcher
from advanced_qgc_replacement import MissionReplacementCoordinator
from advanced_qgc_mission_bridge import convert_upload
from advanced_qgc_communication import AdvancedCommunication
from advanced_mavlink_commands import AdvancedMAVLinkCommands

from test_advanced_command_integration import (
    M, Connection, Receiver,
    command, arm, start, send,
)

checks = 0
groups = 0

ACCEPTED = M.MAV_RESULT_ACCEPTED
FAILED = M.MAV_RESULT_FAILED
PROGRESS = M.MAV_RESULT_IN_PROGRESS

START = M.MAV_CMD_MISSION_START
PAUSE = M.MAV_CMD_DO_PAUSE_CONTINUE
ABORT = M.MAV_CMD_DO_FLIGHTTERMINATION


def check(condition, label):
    global checks

    if not condition:
        print("FAIL |", label)
        raise AssertionError(label)

    checks += 1
    print("PASS |", label)


def group(label):
    global groups
    groups += 1
    print("\n" + "=" * 70)
    print("EXPERIMENT", groups, "|", label)
    print("=" * 70)


def pause():
    return command(PAUSE, 0)


def resume():
    return command(PAUSE, 1)


def abort(confirmation=0):
    return command(
        ABORT, 1,
        confirmation=confirmation,
    )


class Gate:

    def __init__(self, accepted=True, exception=False,
                 timeout=False):

        self.entered = Event()
        self.release = Event()

        self.accepted = accepted
        self.exception = exception
        self.timeout = timeout

        self.future = Future()


class Adapter:

    def __init__(self):
        self.status = "IDLE"
        self.calls = []
        self.gates = {}
        self.close_failures = 0

    def prepare(self, config):
        self.calls.append("prepare")
        self.status = "READY"

    def poll(self):
        return self.get_state()

    def retire(self):
        self.calls.append("retire")
        self.status = "IDLE"
        return True

    def execute(self, name, target):

        self.calls.append(name)
        gate = self.gates.get(name)

        if gate is not None:

            gate.entered.set()

            if gate.timeout:
                return gate.future

            if not gate.release.wait(5):
                raise TimeoutError(
                    "Controlled adapter gate expired"
                )

            if gate.exception:
                raise RuntimeError(
                    "Injected execution exception"
                )

            if not gate.accepted:
                return False

        self.status = target

        if name == "start":
            return self.get_state()

        return True

    def start(self):
        return self.execute("start", "RUNNING")

    def pause(self):
        return self.execute("pause", "PAUSED")

    def resume(self):
        return self.execute("resume", "RUNNING")

    def abort(self):
        return self.execute("abort", "ABORTED")

    def close(self):
        self.calls.append("close")

        if self.close_failures:
            self.close_failures -= 1
            return False

        self.status = "CLOSED"
        return True

    def get_state(self):
        return {
            "status": self.status,
            "simulation_only": True,
            "preparation_pending": False,
        }

    def get_diagnostics(self):
        return {
            "status": self.status,
            "calls": list(self.calls),
        }


class Rig:

    def __init__(self, command_timeout=2.0):

        self.adapter = Adapter()

        self.dispatcher = AdvancedQGCDispatcher(
            factory=lambda: self.adapter,
            command_timeout=command_timeout,
        )

        self.coordinator = MissionReplacementCoordinator(
            self.dispatcher
        )

        self.connection = Connection()
        self.receiver = Receiver()

        self.handler = AdvancedMAVLinkCommands(
            self.connection,
            self.receiver,
            self.coordinator,
            M,
            enable_termination=True,
        )

        self.service = AdvancedCommunication(
            self.connection,
            self.receiver,
            self.coordinator,
            command_handler=self.handler,
        )

        self.upload = convert_upload(
            [(54.18, 12.09), (54.18015, 12.09)],
            vessel_position=(54.18, 12.09),
            initial_soc=80.,
            initial_speed_mps=1.,
            deadline_s=300.,
            wind_mode="MANUAL",
            wind_speed=7.,
            wind_direction=270.,
        )

    def __enter__(self):

        try:
            self.coordinator.replace(self.upload)

            self.wait(
                lambda: self.coordinator.ready,
                "Mission preparation",
            )

            self.send(arm())

            self.latest(
                M.MAV_CMD_COMPONENT_ARM_DISARM,
                ACCEPTED,
            )

            check(
                self.handler.armed,
                "Mission authorization established",
            )

            return self

        except BaseException:
            self.cleanup()
            raise

    def __exit__(self, exc_type, exc, tb):
        self.cleanup()
        return False

    def wait(self, predicate, label, timeout=5.0):

        deadline = monotonic() + timeout

        while monotonic() < deadline:

            if predicate():
                return

            self.service.step()
            sleep(.002)

        raise TimeoutError(
            f"{label}: "
            f"status={self.coordinator.status}, "
            f"operation={self.dispatcher.pending_operation}, "
            f"error={self.coordinator.error}, "
            f"diagnostics={self.service.get_diagnostics()}"
        )

    def send(self, *messages):
        return send(
            self.connection,
            self.service,
            *messages,
        )

    def latest(self, command_id, result):

        actual = self.connection.acks[-1]

        check(
            actual[0:2] == (command_id, result),
            f"ACK command={command_id}, result={result}",
        )

        check(
            actual[4:6] == (255, 190),
            "ACK recipient preserved",
        )

    def final_results(self, offset):

        return [
            tuple(a[:2])
            for a in self.connection.acks[offset:]
            if a[1] != PROGRESS
        ]

    def gate(self, name, **settings):

        gate = Gate(**settings)
        self.adapter.gates[name] = gate
        return gate

    def enter_gate(self, gate, name):

        self.wait(
            gate.entered.is_set,
            name + " owner entry",
        )

        check(
            self.dispatcher.pending_operation == name,
            name + " genuinely outstanding",
        )

    def complete(self, message, command_id, state):

        self.send(message)

        self.latest(command_id, PROGRESS)

        self.wait(
            lambda: (
                self.handler.pending_count == 0
                and self.coordinator.status == state
            ),
            "Command completion: " + state,
        )

        self.latest(command_id, ACCEPTED)

    def running(self):
        self.complete(start(), START, "RUNNING")

    def paused(self):
        self.running()
        self.complete(pause(), PAUSE, "PAUSED")

    def cleanup(self):

        for gate in self.adapter.gates.values():
            gate.release.set()

        if not self.service.closed:

            closed = self.service.shutdown(
                timeout=5.0,
                period=.002,
            )

            if not closed:
                closed = self.service.shutdown(
                    timeout=5.0,
                    period=.002,
                )

            check(closed, "Shutdown confirmed")

        check(self.service.closed, "Service closed")
        check(self.connection.closed, "Transport closed")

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
            "Dispatcher has no outstanding operation",
        )

        check(
            self.handler.pending_count == 0,
            "No unresolved command",
        )

        check(
            not self.handler.armed,
            "Authorization removed",
        )

        check(
            self.handler.manager.correlation_errors == 0,
            "No result correlation error",
        )

        check(
            self.connection.events[-1] == ("SOCKET_CLOSE",),
            "Socket closure follows ACK processing",
        )


def priority_case(name, accepted=True,
                  abort_accepted=True):

    with Rig() as r:

        if name == "pause":
            r.running()

        elif name == "resume":
            r.paused()

        message, command_id = {
            "start": (start(), START),
            "pause": (pause(), PAUSE),
            "resume": (resume(), PAUSE),
        }[name]

        gate = r.gate(
            name,
            accepted=accepted,
        )

        abort_gate = r.gate(
            "abort",
            accepted=abort_accepted,
        )

        generation = r.coordinator.generation
        offset = len(r.connection.acks)

        r.send(message)
        r.latest(command_id, PROGRESS)

        r.enter_gate(gate, name)

        r.send(abort())
        r.latest(ABORT, PROGRESS)

        check(
            r.handler.pending_count == 2,
            "Original command and ABORT both pending",
        )

        check(
            r.handler.manager.abort_pending,
            "Current-generation priority ABORT registered",
        )

        check(
            r.adapter.calls.count("abort") == 0,
            "ABORT not executed concurrently",
        )

        r.send(abort(confirmation=1))
        r.latest(ABORT, PROGRESS)

        check(
            r.handler.pending_count == 2,
            "Duplicate ABORT did not create transaction",
        )

        check(
            not r.final_results(offset),
            "No premature final acknowledgement",
        )

        gate.release.set()

        r.enter_gate(abort_gate, "abort")

        r.wait(
            lambda: r.handler.pending_count == 1,
            "Original command result collected",
        )

        check(
            r.final_results(offset) == [
                (
                    command_id,
                    ACCEPTED if accepted else FAILED,
                )
            ],
            "Original final ACK precedes ABORT completion",
        )

        check(
            r.handler.manager.abort_pending,
            "ABORT remains pending",
        )

        check(
            not r.service.closing,
            "No premature lifecycle shutdown",
        )

        check(
            r.handler.armed == accepted,
            "Authorization matches original command result",
        )

        for _ in range(10):
            r.service.step()
            sleep(.002)

        check(
            not r.service.closing,
            "Priority recovery survives repeated service ticks",
        )

        check(
            r.coordinator.generation == generation,
            "Mission generation unchanged",
        )

        abort_gate.release.set()

        if abort_accepted:

            r.wait(
                lambda: (
                    r.coordinator.status == "ABORTED"
                    and r.handler.pending_count == 0
                ),
                "ABORT completion",
            )

            check(
                r.final_results(offset) == [
                    (
                        command_id,
                        ACCEPTED if accepted else FAILED,
                    ),
                    (ABORT, ACCEPTED),
                ],
                "Exactly two ordered final results",
            )

            check(
                not r.handler.armed,
                "ABORT removes authorization",
            )

            check(
                not r.service.closing,
                "Successful cancellation avoids shutdown",
            )

            check(
                r.service.lifecycle_shutdowns == 0,
                "No spurious lifecycle fault",
            )

            r.send(abort(confirmation=2))
            r.latest(ABORT, ACCEPTED)

            check(
                r.adapter.calls.count("abort") == 1,
                "Completed ABORT retry did not execute again",
            )

            check(
                r.handler.manager.replay_hits == 1,
                "Completed ABORT replay recorded",
            )

        else:

            r.wait(
                lambda: r.service.closed,
                "Lifecycle shutdown after failed ABORT",
            )

            check(
                r.final_results(offset) == [
                    (command_id, FAILED),
                    (ABORT, FAILED),
                ],
                "Both rejected commands resolved",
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
            r.adapter.calls.count("abort") == 1,
            "Exactly one backend ABORT execution",
        )


def main():

    baseline = {
        t.ident for t in threads()
        if t.name.startswith("qgc-owner")
    }

    group("A: START superseded before dispatch")

    with Rig() as r:

        offset = len(r.connection.acks)

        r.send(start(), abort())

        r.wait(
            lambda: (
                r.coordinator.status == "ABORTED"
                and r.handler.pending_count == 0
            ),
            "Superseded START cancellation",
        )

        check(
            r.adapter.calls.count("start") == 0,
            "Superseded START never executed",
        )

        check(
            r.adapter.calls.count("abort") == 1,
            "ABORT executed once",
        )

        check(
            r.final_results(offset) == [
                (START, FAILED),
                (ABORT, ACCEPTED),
            ],
            "Superseded START and ABORT ACK order",
        )

        check(
            not r.service.closing,
            "No unnecessary shutdown",
        )

    group("B: Priority ABORT during successful START")
    priority_case("start")

    group("C: Priority ABORT during rejected START")
    priority_case("start", accepted=False)

    group("D: Priority ABORT during rejected PAUSE")
    priority_case("pause", accepted=False)

    group("E: Priority ABORT during rejected RESUME")
    priority_case("resume", accepted=False)

    group("F: PAUSE rejection followed by ABORT rejection")
    priority_case(
        "pause",
        accepted=False,
        abort_accepted=False,
    )

    group("G: Dedicated pending and completed ABORT replay")

    with Rig() as r:

        r.running()

        gate = r.gate("abort")
        offset = len(r.connection.acks)

        r.send(abort())
        r.enter_gate(gate, "abort")

        for confirmation in (0, 1, 2):

            r.send(abort(confirmation))
            r.latest(ABORT, PROGRESS)

        check(
            r.handler.pending_count == 1,
            "Single pending ABORT transaction",
        )

        check(
            not r.final_results(offset),
            "No final ACK before execution",
        )

        gate.release.set()

        r.wait(
            lambda: (
                r.coordinator.status == "ABORTED"
                and r.handler.pending_count == 0
            ),
            "ABORT replay completion",
        )

        check(
            r.final_results(offset) == [
                (ABORT, ACCEPTED)
            ],
            "One original final ACK",
        )

        for confirmation in (1, 2):

            r.send(abort(confirmation))
            r.latest(ABORT, ACCEPTED)

        check(
            r.adapter.calls.count("abort") == 1,
            "Replay never redispatches ABORT",
        )

        check(
            r.handler.manager.duplicates == 3,
            "Three pending duplicates recorded",
        )

        check(
            r.handler.manager.replay_hits == 2,
            "Two completed replay hits recorded",
        )

    group("H: Shutdown while priority ABORT queued")

    with Rig() as r:

        gate = r.gate("start")
        offset = len(r.connection.acks)

        r.send(start())
        r.enter_gate(gate, "start")

        r.send(abort())
        r.latest(ABORT, PROGRESS)

        r.service.request_shutdown()

        check(
            r.service.closing,
            "Shutdown requested",
        )

        check(
            not r.connection.closed,
            "Socket retained during pending execution",
        )

        gate.release.set()

        r.wait(
            lambda: r.service.closed,
            "Shutdown with pending priority ABORT",
        )

        check(
            r.final_results(offset) == [
                (START, ACCEPTED),
                (ABORT, FAILED),
            ],
            "Executed START and cancelled ABORT resolved",
        )

        check(
            r.adapter.calls.count("abort") == 0,
            "Shutdown superseded queued ABORT",
        )

    group("I: Failed closure and explicit retry")

    with Rig() as r:

        r.running()
        r.adapter.close_failures = 1

        result = r.service.shutdown(
            timeout=3.0,
            period=.002,
        )

        check(
            result is False,
            "First closure reports failure",
        )

        check(
            r.coordinator.status == "ERROR",
            "Closure failure visible",
        )

        check(
            not r.connection.closed,
            "Transport retained for recovery",
        )

        check(
            not r.handler.armed,
            "Authorization removed during closure failure",
        )

        check(
            r.service.shutdown(
                timeout=3.0,
                period=.002,
            ),
            "Explicit closure retry succeeds",
        )

        check(
            r.adapter.calls.count("close") == 2,
            "Exactly two closure attempts",
        )

    group("J: Dispatcher future acknowledgement timeout")

    with Rig(command_timeout=.5) as r:

        r.running()

        gate = r.gate(
            "pause",
            timeout=True,
        )

        offset = len(r.connection.acks)

        r.send(pause())
        r.enter_gate(gate, "pause")

        r.send(abort())
        r.latest(ABORT, PROGRESS)

        r.wait(
            lambda: r.service.closed,
            "Uncertain command shutdown",
        )

        check(
            r.final_results(offset) == [
                (PAUSE, FAILED),
                (ABORT, FAILED),
            ],
            "Timeout and queued ABORT both resolved",
        )

        check(
            r.adapter.calls.count("abort") == 0,
            "Uncertain execution blocks normal ABORT dispatch",
        )

        check(
            not gate.future.done(),
            "Timeout did not fabricate future completion",
        )

        check(
            "timed out" in str(r.coordinator.error),
            "Timeout cause retained",
        )

        gate.future.cancel()

    group("K: Execution exception with priority ABORT")

    with Rig() as r:

        r.running()

        gate = r.gate(
            "pause",
            exception=True,
        )

        offset = len(r.connection.acks)

        r.send(pause())
        r.enter_gate(gate, "pause")

        r.send(abort())
        r.latest(ABORT, PROGRESS)

        gate.release.set()

        r.wait(
            lambda: r.service.closed,
            "Exception shutdown",
        )

        check(
            r.final_results(offset) == [
                (PAUSE, FAILED),
                (ABORT, FAILED),
            ],
            "Exception and queued ABORT resolved",
        )

        check(
            r.adapter.calls.count("abort") == 0,
            "Backend error prevents further normal dispatch",
        )

        check(
            "Injected execution exception"
            in str(r.coordinator.error),
            "Original exception retained",
        )

    group("L: Dispatcher thread cleanup")

    deadline = monotonic() + 5.0

    while monotonic() < deadline:

        current = {
            t.ident for t in threads()
            if t.name.startswith("qgc-owner")
        }

        if current == baseline:
            break

        sleep(.01)

    check(
        current == baseline,
        "No additional dispatcher owner threads",
    )

    check(groups == 12, "All experiment groups executed")

    print("\n========== VALIDATION SUMMARY ==========")
    print(f"EXPERIMENT GROUPS: {groups} / 12")
    print(f"PASSED: {checks} / {checks}")


if __name__ == "__main__":
    main()
