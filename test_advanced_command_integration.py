import os

os.environ["MAVLINK20"] = "1"

from collections import deque

from pymavlink.dialects.v20 import all as M

from advanced_qgc_communication import AdvancedCommunication
from advanced_mavlink_commands import AdvancedMAVLinkCommands


checks = 0


def check(condition, description):
    global checks

    if not condition:
        print("FAIL |", description)
        raise AssertionError(description)

    checks += 1
    print("PASS |", description)


class Connection:

    def __init__(self):
        self.incoming = deque()
        self.acks = []
        self.events = []
        self.closed = False
        self.fail_ack = False
        self.mav = self

    def recv_match(self, blocking=False):
        assert blocking is False
        assert not self.closed

        if self.incoming:
            return self.incoming.popleft()

        return None

    def command_ack_send(self, *args):
        assert not self.closed

        if self.fail_ack:
            raise OSError("Injected ACK transmission failure")

        self.acks.append(args)
        self.events.append(("ACK", args[0], args[1]))

    def close(self):
        self.events.append(("SOCKET_CLOSE",))
        self.closed = True


class Receiver:

    def __init__(self):
        self.receiving = False
        self.ticks = 0
        self.missions = 0

    def handle_message(self, message):
        if message.get_type().startswith("MISSION_"):
            self.missions += 1
            return True

        return False

    def tick(self):
        self.ticks += 1
        return False


class Coordinator:

    def __init__(self, connection):
        self.connection = connection
        self.status = "READY"
        self.generation = 1
        self.backend_generation = 1
        self.upload = object()

        self.results = deque()
        self.pending = None
        self.calls = []

        self.closing = False
        self.close_calls = 0
        self.close_allowed = True
        self.close_failure = False

        self.ticks = 0

    @property
    def ready(self):
        return (
            self.status == "READY"
            and self.pending is None
            and not self.closing
        )

    def get_state(self):
        return {"status": self.status}

    def collect_command_result(self):
        if self.results:
            return self.results.popleft()

        return None

    def _queue(self, name):
        if self.closing or self.pending is not None:
            raise RuntimeError("Command unavailable")

        self.calls.append(name)
        self.pending = name
        return True

    def start(self):
        return self._queue("start")

    def pause(self):
        return self._queue("pause")

    def resume(self):
        return self._queue("resume")

    def abort(self):
        return self._queue("abort")

    def complete(self, accepted=True):
        name = self.pending
        assert name is not None

        self.pending = None

        if accepted:
            self.status = {
                "start": "RUNNING",
                "pause": "PAUSED",
                "resume": "RUNNING",
                "abort": "ABORTED",
            }[name]

        self.results.append({
            "command": name,
            "generation": self.generation,
            "accepted": accepted,
            "error": None if accepted else "Injected rejection",
        })

    def close(self):
        self.close_calls += 1
        self.closing = True
        self.connection.events.append(("BACKEND_CLOSE_REQUEST",))

    def tick(self):
        self.ticks += 1

        if self.closing:

            if self.close_failure:
                self.status = "ERROR"
                self.closing = False
                return self.status

            if self.pending is not None:
                self.complete(False)

            if self.close_allowed:
                self.status = "CLOSED"
                self.upload = None
                self.backend_generation = None

                self.connection.events.append(
                    ("BACKEND_CLOSED",)
                )
            else:
                self.status = "CLOSING"

        return self.status


def wire(message, system=255, component=190):
    encoder = M.MAVLink(
        None,
        srcSystem=system,
        srcComponent=component,
    )

    decoder = M.MAVLink(None)

    decoded = decoder.parse_char(
        message.pack(encoder)
    )

    assert decoded is not None

    return decoded


def command(
    command_id,
    p1=0,
    p2=0,
    confirmation=0,
    system=255,
    component=190,
):
    return wire(
        M.MAVLink_command_long_message(
            42,
            1,
            command_id,
            confirmation,
            p1,
            p2,
            0,
            0,
            0,
            0,
            0,
        ),
        system,
        component,
    )


def arm():
    return command(
        M.MAV_CMD_COMPONENT_ARM_DISARM,
        1,
    )


def start():
    return command(M.MAV_CMD_MISSION_START)


def heartbeat():
    return wire(
        M.MAVLink_heartbeat_message(
            M.MAV_TYPE_GCS,
            M.MAV_AUTOPILOT_INVALID,
            0,
            0,
            M.MAV_STATE_ACTIVE,
            3,
        )
    )


def fixture(budget=64, enabled=True):
    connection = Connection()
    receiver = Receiver()
    coordinator = Coordinator(connection)

    handler = AdvancedMAVLinkCommands(
        connection,
        receiver,
        coordinator,
        M,
        enable_termination=True,
    )

    service = AdvancedCommunication(
        connection,
        receiver,
        coordinator,
        maximum_messages=budget,
        command_handler=handler if enabled else None,
    )

    return connection, receiver, coordinator, handler, service


def send(connection, service, *messages):
    connection.incoming.extend(messages)
    return service.step()


def ack(connection, command_id, result):
    actual = connection.acks[-1]

    check(actual[0] == command_id, "ACK command ID")
    check(actual[1] == result, "ACK result")
    check(actual[4:6] == (255, 190), "ACK target")


def arm_and_start(connection, coordinator, handler, service):
    send(connection, service, arm())

    ack(
        connection,
        M.MAV_CMD_COMPONENT_ARM_DISARM,
        M.MAV_RESULT_ACCEPTED,
    )

    check(handler.armed, "Authorization established")

    send(connection, service, start())

    ack(
        connection,
        M.MAV_CMD_MISSION_START,
        M.MAV_RESULT_IN_PROGRESS,
    )

    check(handler.pending_count == 1, "START pending")
    check(coordinator.calls == ["start"], "One START submission")


def finish(service, connection, handler):
    check(service.shutdown(), "Shutdown confirmed")
    check(service.closed, "Service closed")
    check(connection.closed, "Transport closed")
    check(handler.pending_count == 0, "No pending commands")
    check(not handler.armed, "Authorization revoked")


def main():

    print("\nA: Dependency identity and legacy compatibility")

    c, r, backend, h, service = fixture()

    for wrong in (
        (Connection(), r, backend),
        (c, Receiver(), backend),
        (c, r, Coordinator(c)),
    ):
        rejected = False

        try:
            AdvancedCommunication(
                *wrong,
                command_handler=h,
            )
        except ValueError:
            rejected = True

        check(rejected, "Mismatched dependency rejected")

    rejected = False

    try:
        service.start()
    except RuntimeError:
        rejected = True

    check(rejected, "Direct START bypass blocked")
    check(not backend.calls, "No unauthorized dispatch")

    finish(service, c, h)

    c, r, backend, h, service = fixture(enabled=False)

    check(service.ready, "Legacy service ready")
    check(service.start() is True, "Legacy START remains available")
    check(backend.calls == ["start"], "Legacy dispatch preserved")

    check(service.shutdown(), "Legacy shutdown confirmed")


    print("\nB: Mixed traffic and processing budget")

    c, r, backend, h, service = fixture(budget=3)

    mission = wire(
        M.MAVLink_mission_request_list_message(
            42, 1, 0
        )
    )

    send(
        c,
        service,
        heartbeat(),
        mission,
        arm(),
        heartbeat(),
        heartbeat(),
    )

    d = service.get_diagnostics()

    check(d["messages_received"] == 3, "Budget respected")
    check(d["messages_handled"] == 2, "Mission and command routed")
    check(d["messages_unhandled"] == 1, "Heartbeat unhandled")
    check(d["budget_exhaustions"] == 1, "Budget exhaustion counted")
    check(len(c.incoming) == 2, "Remaining messages retained")
    check(r.missions == 1, "Mission routed exactly once")
    check(h.armed, "Command routed successfully")
    check(backend.ticks == 1, "Backend advanced despite flood")

    service.step()

    check(not c.incoming, "Remaining messages processed")
    check(backend.ticks == 2, "Backend continues advancing")

    finish(service, c, h)


    print("\nC: Asynchronous START and retransmission")

    c, r, backend, h, service = fixture()

    arm_and_start(c, backend, h, service)

    send(
        c,
        service,
        command(
            M.MAV_CMD_MISSION_START,
            confirmation=1,
        ),
    )

    check(backend.calls == ["start"], "Duplicate not reexecuted")

    count = len(c.acks)
    service.step()

    check(len(c.acks) == count, "No premature final ACK")

    backend.complete()
    service.step()

    ack(
        c,
        M.MAV_CMD_MISSION_START,
        M.MAV_RESULT_ACCEPTED,
    )

    check(backend.status == "RUNNING", "START confirmed")
    check(h.pending_count == 0, "START released")

    count = len(c.acks)
    service.step()

    check(len(c.acks) == count, "Final ACK emitted once")

    finish(service, c, h)


    print("\nD: PAUSE, RESUME and explicit simulation ABORT")

    c, r, backend, h, service = fixture()

    arm_and_start(c, backend, h, service)

    backend.complete()
    service.step()

    for name, command_id, p1, expected in (
        (
            "pause",
            M.MAV_CMD_DO_PAUSE_CONTINUE,
            0,
            "PAUSED",
        ),
        (
            "resume",
            M.MAV_CMD_DO_PAUSE_CONTINUE,
            1,
            "RUNNING",
        ),
        (
            "abort",
            M.MAV_CMD_DO_FLIGHTTERMINATION,
            1,
            "ABORTED",
        ),
    ):
        send(c, service, command(command_id, p1))

        ack(c, command_id, M.MAV_RESULT_IN_PROGRESS)

        check(backend.pending == name, "Correct backend operation")

        backend.complete()
        service.step()

        ack(c, command_id, M.MAV_RESULT_ACCEPTED)

        check(backend.status == expected, "Expected backend state")
        check(h.pending_count == 0, "Command released")

    check(not h.armed, "ABORT revokes authorization")

    finish(service, c, h)


    print("\nE: ACK failure inside receive batch")

    c, r, backend, h, service = fixture()

    send(c, service, arm())

    check(h.armed, "Initially armed")

    c.fail_ack = True
    backend.close_allowed = False

    ticks = r.ticks

    send(
        c,
        service,
        start(),
        arm(),
        heartbeat(),
    )

    check(h.faulted, "ACK transport fault detected")
    check(service.closing, "Automatic shutdown requested")
    check(backend.close_calls == 1, "Backend closure requested")
    check(not h.armed, "Fault revokes authorization")
    check(len(c.incoming) == 2, "Fault stops remaining batch")
    check(r.ticks == ticks, "Upload retries stopped")
    check(backend.calls == ["start"], "No additional dispatch")
    check(h.pending_count == 0, "Failed START resolved")
    check(not c.closed, "Socket retained until backend closes")
    check(
        service.get_diagnostics()["command_fault"] is not None,
        "Fault reason retained",
    )

    c.fail_ack = False
    backend.close_allowed = True

    service.step()

    check(service.closed, "Fault shutdown completed")
    check(c.closed, "Socket closed after backend")
    check(len(c.incoming) == 2, "Shutdown blocks queued traffic")


    print("\nF: Correlation fault triggers backend shutdown")

    c, r, backend, h, service = fixture()

    arm_and_start(c, backend, h, service)

    backend.complete()
    service.step()

    check(backend.status == "RUNNING", "Backend initially running")

    backend.results.append({
        "command": "pause",
        "generation": 1,
        "accepted": True,
        "error": None,
    })

    service.step()

    check(h.faulted, "Unmatched result detected")
    check(service.closing, "Correlation fault triggers shutdown")
    check(backend.close_calls == 1, "Backend closure requested")
    check(not h.armed, "Correlation fault disarms")
    check(not c.closed, "No premature socket closure")

    service.step()

    check(backend.status == "CLOSED", "Backend closure confirmed")
    check(service.closed, "Service closure confirmed")
    check(c.closed, "Transport released")


    print("\nG: Shutdown with pending START")

    c, r, backend, h, service = fixture()

    arm_and_start(c, backend, h, service)

    service.request_shutdown()

    check(not h.armed, "Immediate disarming")
    check(h.pending_count == 1, "Pending identity retained")

    c.incoming.append(start())

    service.step()

    ack(
        c,
        M.MAV_CMD_MISSION_START,
        M.MAV_RESULT_FAILED,
    )

    check(h.pending_count == 0, "Pending command resolved")
    check(service.closed, "Shutdown completed")
    check(len(c.incoming) == 1, "No execution during shutdown")

    final_ack = (
        "ACK",
        M.MAV_CMD_MISSION_START,
        M.MAV_RESULT_FAILED,
    )

    check(
        c.events.index(final_ack)
        < c.events.index(("SOCKET_CLOSE",)),
        "Final ACK attempted before socket closure",
    )

    check(
        c.events.index(("BACKEND_CLOSED",))
        < c.events.index(("SOCKET_CLOSE",)),
        "Backend closure precedes transport closure",
    )


    print("\nH: Failed backend closure and explicit retry")

    c, r, backend, h, service = fixture()

    backend.close_failure = True

    check(
        service.shutdown(timeout=0.1) is False,
        "Incomplete shutdown exposed",
    )

    check(not service.closed, "Service not falsely closed")
    check(not c.closed, "Transport retained")
    check(service.closing, "Shutdown remains latched")
    check(not h.armed, "Authorization remains revoked")

    backend.close_failure = False

    check(service.shutdown(), "Explicit shutdown retry succeeds")
    check(backend.close_calls == 2, "Closure retried")
    check(c.closed, "Transport released after retry")


    print("\nI: Shutdown timeout and delayed completion")

    c, r, backend, h, service = fixture()

    backend.close_allowed = False

    check(
        service.shutdown(timeout=0.02, period=0.005) is False,
        "Shutdown waiting budget respected",
    )

    check(not c.closed, "Transport retained during timeout")

    backend.close_allowed = True

    service.step()

    check(service.closed, "Delayed closure completed")
    check(c.closed, "Transport released")


    print("\nJ: Coordinator ERROR triggers shutdown")

    c, r, backend, h, service = fixture()

    send(c, service, arm())

    backend.status = "ERROR"

    service.step()

    check(service.closing, "Coordinator error initiates shutdown")
    check(not h.armed, "Coordinator error revokes authorization")
    check(backend.close_calls == 1, "Backend shutdown requested")

    service.step()

    check(service.closed, "Coordinator error shutdown completed")


    print("\nK: Closed backend with unresolved command")

    c, r, backend, h, service = fixture()

    arm_and_start(c, backend, h, service)

    # Deliberately violate the coordinator completion contract.
    # This verifies the defensive closure guard.

    backend.pending = None

    service.request_shutdown()

    status = service.step()

    check(status == "ERROR", "Unresolved closure reported as error")
    check(not service.closed, "No false successful shutdown")
    check(not c.closed, "Socket retained for unresolved command")
    check(h.pending_count == 1, "Unresolved identity retained")

    check(
        service.command_fault
        == "Backend closed with unresolved commands",
        "Defensive fault reason recorded",
    )

    # Restore a completion for the original transaction.

    backend.results.append({
        "command": "start",
        "generation": 1,
        "accepted": False,
        "error": "Injected delayed cancellation",
    })

    service.step()

    check(h.pending_count == 0, "Delayed result resolved")
    check(service.closed, "Closure completes after resolution")


    print("\nL: Pre-existing handler fault")

    c, r, backend, h, service = fixture()

    c.fail_ack = True

    h.handle_message(arm())

    check(h.faulted, "Pre-existing transport fault")

    c.incoming.append(start())

    service.step()

    check(service.closed, "Pre-existing fault closes service")
    check(not backend.calls, "No command executed")
    check(len(c.incoming) == 1, "Receive loop not entered")


    print(
        "\nADVANCED COMMAND INTEGRATION CHECKS PASSED:",
        checks,
        "/",
        checks,
    )


if __name__ == "__main__":
    main()
