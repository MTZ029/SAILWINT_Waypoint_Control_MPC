"""Independent advanced command decoder validation."""

import os

os.environ["MAVLINK20"] = "1"

from pymavlink import mavutil

from advanced_command_protocol import (
    AdvancedCommandDecoder,
    Decision,
    Operation,
)

M = mavutil.mavlink

checks = []


def check(name, condition):
    result = bool(condition)
    checks.append(result)

    print(
        ("PASS" if result else "FAIL") + " | " + name,
        flush=True,
    )

    if not result:
        raise AssertionError(name)


def wire_roundtrip(message, system=255, component=190):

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
    code,
    p1=0,
    p2=0,
    *,
    target=42,
    component=1,
    confirmation=0,
    source=255,
    source_component=190,
):
    message = M.MAVLink_command_long_message(
        target,
        component,
        code,
        confirmation,
        p1,
        p2,
        0, 0, 0, 0, 0,
    )

    return wire_roundtrip(
        message,
        source,
        source_component,
    )


def main():

    decoder = AdvancedCommandDecoder(M)

    flag = M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED

    print("\nA: Valid command decoding")

    valid = [
        (
            "ARM",
            command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1),
            Operation.ARM,
        ),
        (
            "DISARM",
            command(M.MAV_CMD_COMPONENT_ARM_DISARM, 0),
            Operation.DISARM,
        ),
        (
            "START",
            command(M.MAV_CMD_MISSION_START),
            Operation.START,
        ),
        (
            "PAUSE",
            command(M.MAV_CMD_DO_PAUSE_CONTINUE, 0),
            Operation.PAUSE,
        ),
        (
            "RESUME",
            command(M.MAV_CMD_DO_PAUSE_CONTINUE, 1),
            Operation.RESUME,
        ),
        (
            "HOLD",
            command(M.MAV_CMD_DO_SET_MODE, flag, 4),
            Operation.HOLD,
        ),
        (
            "AUTO",
            command(M.MAV_CMD_DO_SET_MODE, flag, 10),
            Operation.AUTO,
        ),
        (
            "ABORT",
            command(M.MAV_CMD_DO_FLIGHTTERMINATION, 1),
            Operation.ABORT,
        ),
    ]

    for name, message, operation in valid:

        decoded = decoder.decode(message)

        check(
            name + " recognized",
            decoded.decision == Decision.VALID,
        )

        check(
            name + " mapped correctly",
            decoded.operation == operation,
        )

        check(
            name + " requires ACK",
            decoded.requires_ack,
        )

        check(
            name + " source preserved",
            decoded.source == (255, 190),
        )

        check(
            name + " command ID preserved",
            decoded.command == message.command,
        )

    print("\nB: Address filtering")

    for name, message in (
        (
            "Wrong system",
            command(M.MAV_CMD_MISSION_START, target=43),
        ),
        (
            "Broadcast system",
            command(M.MAV_CMD_MISSION_START, target=0),
        ),
        (
            "Wrong component",
            command(M.MAV_CMD_MISSION_START, component=2),
        ),
    ):
        decoded = decoder.decode(message)

        check(
            name + " ignored",
            decoded.decision == Decision.IGNORED,
        )

        check(
            name + " does not request ACK",
            not decoded.requires_ack,
        )

    decoded = decoder.decode(
        command(
            M.MAV_CMD_MISSION_START,
            component=0,
        )
    )

    check(
        "All-components target supported",
        decoded.decision == Decision.VALID,
    )

    print("\nC: Invalid parameters")

    invalid = [
        (
            "Invalid arm value",
            command(M.MAV_CMD_COMPONENT_ARM_DISARM, 2),
        ),
        (
            "Forced arm",
            command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1, 21196),
        ),
        (
            "Forced disarm",
            command(M.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196),
        ),
        (
            "NaN arm",
            command(M.MAV_CMD_COMPONENT_ARM_DISARM, float("nan")),
        ),
        (
            "Infinite arm parameter",
            command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1, float("inf")),
        ),
        (
            "Invalid pause",
            command(M.MAV_CMD_DO_PAUSE_CONTINUE, -1),
        ),
        (
            "NaN pause",
            command(M.MAV_CMD_DO_PAUSE_CONTINUE, float("nan")),
        ),
        (
            "Infinite mission range",
            command(M.MAV_CMD_MISSION_START, float("inf")),
        ),
        (
            "Fractional mode",
            command(M.MAV_CMD_DO_SET_MODE, flag, 4.5),
        ),
        (
            "NaN mode",
            command(M.MAV_CMD_DO_SET_MODE, flag, float("nan")),
        ),
        (
            "Invalid mode flag",
            command(M.MAV_CMD_DO_SET_MODE, -1, 4),
        ),
        (
            "Invalid termination",
            command(M.MAV_CMD_DO_FLIGHTTERMINATION, 0),
        ),
        (
            "Invalid source",
            command(M.MAV_CMD_MISSION_START, source=0),
        ),
    ]

    for name, message in invalid:

        decoded = decoder.decode(message)

        check(
            name + " denied",
            decoded.decision == Decision.DENIED,
        )

        check(
            name + " has no executable operation",
            decoded.operation is None,
        )

    print("\nD: Unsupported operations")

    unsupported = [
        (
            "RTL",
            command(M.MAV_CMD_NAV_RETURN_TO_LAUNCH),
        ),
        (
            "Loiter",
            command(M.MAV_CMD_NAV_LOITER_UNLIM),
        ),
        (
            "GUIDED",
            command(M.MAV_CMD_DO_SET_MODE, flag, 15),
        ),
        (
            "Mode without custom flag",
            command(M.MAV_CMD_DO_SET_MODE, 0, 4),
        ),
        (
            "Partial mission",
            command(M.MAV_CMD_MISSION_START, 1, 2),
        ),
        (
            "Telemetry request not implemented yet",
            command(M.MAV_CMD_REQUEST_MESSAGE),
        ),
    ]

    for name, message in unsupported:

        decoded = decoder.decode(message)

        check(
            name + " unsupported",
            decoded.decision == Decision.UNSUPPORTED,
        )

        check(
            name + " has no executable operation",
            decoded.operation is None,
        )

    print("\nE: SET_MODE decoding")

    for mode, expected in (
        (4, Operation.HOLD),
        (10, Operation.AUTO),
    ):

        message = wire_roundtrip(
            M.MAVLink_set_mode_message(
                42,
                flag,
                mode,
            )
        )

        decoded = decoder.decode(message)

        check(
            f"SET_MODE {mode} recognized",
            decoded.decision == Decision.VALID,
        )

        check(
            f"SET_MODE {mode} mapped correctly",
            decoded.operation == expected,
        )

        check(
            f"SET_MODE {mode} has no COMMAND_ACK",
            not decoded.requires_ack,
        )

    message = wire_roundtrip(
        M.MAVLink_set_mode_message(43, flag, 10)
    )

    check(
        "Foreign SET_MODE target ignored",
        decoder.decode(message).decision
        == Decision.IGNORED,
    )

    print("\nF: Retransmission metadata")

    decoded = decoder.decode(
        command(
            M.MAV_CMD_MISSION_START,
            confirmation=3,
            source=254,
            source_component=191,
        )
    )

    check(
        "Confirmation field retained",
        decoded.confirmation == 3,
    )

    check(
        "Alternative source retained",
        decoded.source == (254, 191),
    )

    check(
        "Retransmission remains a decoded request",
        decoded.operation == Operation.START,
    )

    print("\nG: Non-command messages")

    message = wire_roundtrip(
        M.MAVLink_heartbeat_message(
            6, 8, 0, 0, 4, 3
        )
    )

    check(
        "Heartbeat ignored",
        decoder.decode(message).decision
        == Decision.IGNORED,
    )

    print("\nH: Constructor validation")

    for value in (0, -1, 256, True, 1.5):

        try:
            AdvancedCommandDecoder(M, system_id=value)
        except ValueError:
            rejected = True
        else:
            rejected = False

        check(
            f"Invalid system ID {value!r} rejected",
            rejected,
        )

    print(
        f"\nADVANCED COMMAND DECODER CHECKS PASSED: "
        f"{sum(checks)} / {len(checks)}"
    )


if __name__ == "__main__":
    main()
