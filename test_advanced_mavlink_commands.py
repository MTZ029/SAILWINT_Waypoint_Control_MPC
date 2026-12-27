"""Binary MAVLink 2 command acknowledgement validation.

Controlled coordinator, in-memory transport.
No UDP sockets or numerical backend processes.
"""

from pymavlink.dialects.v20 import all as mav

from advanced_mavlink_commands import (
    AdvancedMAVLinkCommands,
)

from test_advanced_command_manager import (
    Coordinator,
    Receiver,
)


checks = 0

OWNER = (255, 190)
FOREIGN = (254, 191)

ACCEPTED = mav.MAV_RESULT_ACCEPTED
DENIED = mav.MAV_RESULT_DENIED
UNSUPPORTED = mav.MAV_RESULT_UNSUPPORTED
FAILED = mav.MAV_RESULT_FAILED
IN_PROGRESS = mav.MAV_RESULT_IN_PROGRESS


def check(condition, description):

    global checks

    if not condition:
        raise AssertionError(description)

    checks += 1
    print("PASS |", description)


class BinaryTransport:

    def __init__(self):

        self.packets = []
        self.fail = False

        self.mav = mav.MAVLink(
            self,
            srcSystem=42,
            srcComponent=1,
        )

    def write(self, packet):

        if self.fail:
            raise OSError("Injected ACK transport failure")

        self.packets.append(bytes(packet))

        return len(packet)

    def drain(self):

        parser = mav.MAVLink(None)

        messages = []

        for packet in self.packets:

            check(
                packet[0] == 0xFD,
                "Outgoing packet uses MAVLink 2",
            )

            decoded = parser.parse_buffer(packet)

            if decoded:
                messages.extend(decoded)

        self.packets.clear()

        return messages


def fixture(enable_termination=False):

    c = Coordinator()
    r = Receiver()
    transport = BinaryTransport()

    handler = AdvancedMAVLinkCommands(
        transport,
        r,
        c,
        mav,
        enable_termination=enable_termination,
    )

    return c, r, transport, handler


def roundtrip(message, source):

    encoder = mav.MAVLink(
        None,
        srcSystem=source[0],
        srcComponent=source[1],
    )

    packet = message.pack(encoder)

    parser = mav.MAVLink(None)

    messages = parser.parse_buffer(packet)

    if not messages or len(messages) != 1:
        raise AssertionError("Incoming packet decode failed")

    return messages[0]


def command(
    command_id,
    params=(),
    *,
    source=OWNER,
    target_system=42,
    target_component=1,
    confirmation=0,
):

    values = list(params)

    if len(values) > 7:
        raise ValueError("Too many parameters")

    values += [0.0] * (7 - len(values))

    message = mav.MAVLink_command_long_message(
        target_system,
        target_component,
        command_id,
        confirmation,
        *values,
    )

    return roundtrip(message, source)


def set_mode(mode, source=OWNER):

    message = mav.MAVLink_set_mode_message(
        42,
        mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode,
    )

    return roundtrip(message, source)


def ack(
    transport,
    command_id,
    result,
    source=OWNER,
):

    messages = transport.drain()

    check(len(messages) == 1, "Exactly one ACK packet")

    message = messages[0]

    check(
        message.get_type() == "COMMAND_ACK",
        "Packet is COMMAND_ACK",
    )

    check(
        message.command == command_id,
        "ACK command ID preserved",
    )

    check(
        message.result == result,
        "ACK result correct",
    )

    check(
        message.target_system == source[0],
        "ACK target system correct",
    )

    check(
        message.target_component == source[1],
        "ACK target component correct",
    )

    check(
        message.get_srcSystem() == 42,
        "ACK source system correct",
    )

    check(
        message.get_srcComponent() == 1,
        "ACK source component correct",
    )

    expected_progress = (
        255 if result == IN_PROGRESS
        else 100 if result == ACCEPTED
        else 0
    )

    check(
        message.progress == expected_progress,
        "ACK progress correct",
    )

    check(
        message.result_param2 == 0,
        "ACK result_param2 correct",
    )

    return message


def no_ack(transport, description):

    check(transport.drain() == [], description)


ARM = mav.MAV_CMD_COMPONENT_ARM_DISARM
START = mav.MAV_CMD_MISSION_START
PAUSE = mav.MAV_CMD_DO_PAUSE_CONTINUE
ABORT = mav.MAV_CMD_DO_FLIGHTTERMINATION


def arm(handler, transport):

    check(
        handler.handle_message(command(ARM, (1,))),
        "ARM handled",
    )

    ack(transport, ARM, ACCEPTED)

    check(handler.armed, "Simulation armed")


def running(enable_termination=False):

    c, r, t, h = fixture(enable_termination)

    arm(h, t)

    h.handle_message(command(START))

    ack(t, START, IN_PROGRESS)

    c.finish("start")

    h.collect()

    ack(t, START, ACCEPTED)

    return c, r, t, h


def main():

    print("\nA: ARM acknowledgement")

    c, r, t, h = fixture()

    check(not h.armed, "Initially disarmed")

    arm(h, t)

    check(c.calls == [], "ARM does not start backend")

    h.handle_message(
        command(ARM, (1,), source=FOREIGN)
    )

    ack(t, ARM, DENIED, FOREIGN)

    check(h.armed, "Foreign ARM preserves owner")

    h.handle_message(command(ARM, (0,)))

    ack(t, ARM, ACCEPTED)

    check(not h.armed, "DISARM revokes authorization")

    h.handle_message(command(START))

    ack(t, START, DENIED)

    check(c.calls == [], "Unauthorized START not executed")


    print("\nB: Asynchronous START")

    arm(h, t)

    check(
        h.handle_message(command(START)),
        "START handled",
    )

    ack(t, START, IN_PROGRESS)

    check(h.pending_count == 1, "START pending")
    check(c.calls == ["start"], "One backend START")
    check(h.collect() == [], "No premature completion")

    no_ack(t, "No premature final ACK")

    c.finish("start")

    results = h.collect()

    check(len(results) == 1, "One backend result")

    ack(t, START, ACCEPTED)

    check(h.pending_count == 0, "START released")
    check(h.armed, "Running authorization retained")
    check(h.collect() == [], "Result consumed once")

    no_ack(t, "No duplicate final ACK")


    print("\nC: PAUSE and RESUME")

    h.handle_message(command(PAUSE, (0,)))

    ack(t, PAUSE, IN_PROGRESS)

    c.finish("pause")

    h.collect()

    ack(t, PAUSE, ACCEPTED)

    check(c.state == "PAUSED", "Backend paused")

    h.handle_message(command(PAUSE, (1,)))

    ack(t, PAUSE, IN_PROGRESS)

    c.finish("resume")

    h.collect()

    ack(t, PAUSE, ACCEPTED)

    check(c.state == "RUNNING", "Backend resumed")


    print("\nD: SET_MODE without COMMAND_ACK")

    check(
        h.handle_message(set_mode(4)),
        "SET_MODE HOLD handled",
    )

    check(h.pending_count == 1, "HOLD pending")

    no_ack(t, "SET_MODE HOLD has no interim ACK")

    c.finish("pause")

    h.collect()

    no_ack(t, "SET_MODE HOLD has no final ACK")

    check(c.state == "PAUSED", "HOLD paused backend")

    h.handle_message(set_mode(10))

    no_ack(t, "SET_MODE AUTO has no interim ACK")

    c.finish("resume")

    h.collect()

    no_ack(t, "SET_MODE AUTO has no final ACK")

    check(c.state == "RUNNING", "AUTO resumed backend")

    check(
        h.get_diagnostics()["no_ack_results"] == 4,
        "Four SET_MODE results recorded",
    )


    print("\nE: Address filtering and unsupported commands")

    c, r, t, h = fixture()

    h.handle_message(
        command(ARM, (1,), target_system=43)
    )

    no_ack(t, "Wrong-system command ignored")

    h.handle_message(
        command(ARM, (1,), target_component=2)
    )

    no_ack(t, "Wrong-component command ignored")

    h.handle_message(
        command(ARM, (1,), target_system=0)
    )

    no_ack(t, "Broadcast-system command ignored")

    check(
        h.get_diagnostics()["ignored"] == 3,
        "Ignored command count correct",
    )

    h.handle_message(
        command(mav.MAV_CMD_NAV_RETURN_TO_LAUNCH)
    )

    ack(
        t,
        mav.MAV_CMD_NAV_RETURN_TO_LAUNCH,
        UNSUPPORTED,
    )

    h.handle_message(command(ARM, (2,)))

    ack(t, ARM, DENIED)

    heartbeat = mav.MAVLink_heartbeat_message(
        mav.MAV_TYPE_GCS,
        mav.MAV_AUTOPILOT_INVALID,
        0,
        0,
        mav.MAV_STATE_ACTIVE,
        3,
    )

    check(
        not h.handle_message(heartbeat),
        "Non-command heartbeat not consumed",
    )

    no_ack(t, "Heartbeat generates no ACK")

    check(c.calls == [], "Rejected commands never dispatched")


    print("\nF: Termination disabled by default")

    c, r, t, h = running()

    h.handle_message(command(ABORT, (1,)))

    ack(t, ABORT, UNSUPPORTED)

    check(c.calls == ["start"], "Termination not dispatched")
    check(c.state == "RUNNING", "Backend unchanged")
    check(h.armed, "Authorization unchanged")

    check(
        not h.get_diagnostics()["termination_enabled"],
        "Termination disabled by default",
    )


    print("\nG: Explicit simulation ABORT")

    c, r, t, h = running(True)

    h.handle_message(command(ABORT, (1,)))

    ack(t, ABORT, IN_PROGRESS)

    check(h.pending_count == 1, "ABORT pending")

    c.finish("abort")

    h.collect()

    ack(t, ABORT, ACCEPTED)

    check(c.state == "ABORTED", "ABORT confirmed")
    check(not h.armed, "ABORT revokes authorization")
    check(h.pending_count == 0, "ABORT released")


    print("\nH: Pending retransmissions")

    c, r, t, h = fixture()

    arm(h, t)

    h.handle_message(command(START))

    ack(t, START, IN_PROGRESS)

    for confirmation in (1, 2):

        h.handle_message(
            command(
                START,
                confirmation=confirmation,
            )
        )

        ack(t, START, IN_PROGRESS)

    check(c.calls == ["start"], "START executed only once")
    check(h.pending_count == 1, "One pending request")

    check(
        h.get_diagnostics()["manager"]["duplicates"] == 2,
        "Two pending duplicates recorded",
    )

    h.handle_message(command(START, source=FOREIGN))

    ack(t, START, DENIED, FOREIGN)

    c.finish("start")

    h.collect()

    ack(t, START, ACCEPTED)

    check(h.pending_count == 0, "Original transaction released")


    print("\nI: Backend execution failure")

    c, r, t, h = fixture()

    arm(h, t)

    h.handle_message(command(START))

    ack(t, START, IN_PROGRESS)

    c.finish(
        "start",
        accepted=False,
        error="Injected execution failure",
    )

    results = h.collect()

    ack(t, START, FAILED)

    check(
        results[0].reason == "Injected execution failure",
        "Internal failure reason retained",
    )

    check(not h.armed, "Failure disarms")
    check(h.pending_count == 0, "Failed request released")


    print("\nJ: ACK transport failure")

    c, r, t, h = fixture()

    t.fail = True

    h.handle_message(command(ARM, (1,)))

    check(h.faulted, "ACK transmission fault detected")
    check(not h.armed, "Transport fault revokes authorization")

    diagnostics = h.get_diagnostics()

    check(diagnostics["ack_errors"] == 1, "ACK failure counted")
    check(diagnostics["acks_sent"] == 0, "Failed ACK not counted")
    check(diagnostics["transport_fault"] is not None, "Fault retained")
    check(diagnostics["manager"]["closing"], "Manager shutdown requested")

    t.fail = False

    h.handle_message(command(START))

    ack(t, START, DENIED)

    check(c.calls == [], "Faulted handler cannot START")
    check(h.faulted, "Transport fault remains latched")


    print("\nK: Correlation fault propagation")

    c, r, t, h = fixture()

    arm(h, t)

    h.handle_message(command(START))

    ack(t, START, IN_PROGRESS)

    c.finish("start", generation=99)

    h.collect()

    ack(t, START, FAILED)

    check(h.faulted, "Correlation fault exposed")
    check(not h.armed, "Correlation fault disarms")
    check(h.pending_count == 0, "Pending request resolved")

    check(
        h.get_diagnostics()["manager"]["correlation_errors"] == 1,
        "Correlation fault counted",
    )

    h.handle_message(command(ARM, (1,)))

    ack(t, ARM, DENIED)

    print(
        "OBSERVATION | Backend state after correlation fault:",
        c.state,
    )


    print("\nL: Shutdown and diagnostic consistency")

    c, r, t, h = running()

    diagnostics = h.get_diagnostics()

    check(diagnostics["simulation_only"], "Simulation-only flag")
    check(diagnostics["messages"] == 2, "Two commands received")
    check(diagnostics["acks_sent"] == 3, "Three ACKs transmitted")
    check(diagnostics["in_progress_acks"] == 1, "One interim ACK")
    check(diagnostics["final_acks"] == 2, "Two final ACKs")
    check(diagnostics["ack_errors"] == 0, "No ACK errors")
    check(not diagnostics["faulted"], "No handler fault")

    h.request_shutdown()

    check(not h.armed, "Shutdown revokes authorization")

    h.handle_message(command(START))

    ack(t, START, DENIED)

    check(c.calls == ["start"], "Shutdown blocks further execution")

    diagnostics = h.get_diagnostics()

    check(
        diagnostics["acks_sent"]
        == diagnostics["in_progress_acks"]
        + diagnostics["final_acks"],
        "ACK counters consistent",
    )

    check(h.pending_count == 0, "No outstanding commands")

    print("\nFINAL DIAGNOSTICS:", diagnostics)

    print(
        "\nMAVLINK COMMAND HANDLER CHECKS PASSED:",
        checks, "/", checks,
    )


if __name__ == "__main__":
    main()
