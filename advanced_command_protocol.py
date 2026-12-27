"""Simulation-only MAVLink command decoding.

This module does not own sockets, send acknowledgements,
arm a vehicle or execute numerical operations.
"""

import math

from dataclasses import dataclass
from enum import Enum


class Operation(str, Enum):
    ARM = "ARM"
    DISARM = "DISARM"
    START = "START"
    PAUSE = "PAUSE"
    RESUME = "RESUME"
    HOLD = "HOLD"
    AUTO = "AUTO"
    ABORT = "ABORT"


class Decision(str, Enum):
    VALID = "VALID"
    IGNORED = "IGNORED"
    DENIED = "DENIED"
    UNSUPPORTED = "UNSUPPORTED"


@dataclass(frozen=True)
class DecodedCommand:
    decision: Decision
    operation: Operation | None = None
    source: tuple[int, int] | None = None
    command: int | None = None
    confirmation: int = 0
    requires_ack: bool = False
    reason: str = ""


class AdvancedCommandDecoder:

    def __init__(
        self,
        constants,
        *,
        system_id=42,
        component_id=1,
    ):
        for name, value in (
            ("system_id", system_id),
            ("component_id", component_id),
        ):
            if (
                isinstance(value, bool)
                or not isinstance(value, int)
                or not 1 <= value <= 255
            ):
                raise ValueError(f"Invalid {name}")

        self.constants = constants
        self.system_id = system_id
        self.component_id = component_id

    @staticmethod
    def _finite(value):
        return (
            isinstance(value, (int, float))
            and not isinstance(value, bool)
            and math.isfinite(value)
        )

    def decode(self, message):

        kind = message.get_type()

        if kind not in ("COMMAND_LONG", "SET_MODE"):
            return DecodedCommand(
                Decision.IGNORED,
                reason="Not a supported command message",
            )

        if message.target_system != self.system_id:
            return DecodedCommand(
                Decision.IGNORED,
                reason="Wrong target system",
            )

        if (
            kind == "COMMAND_LONG"
            and message.target_component
            not in (0, self.component_id)
        ):
            return DecodedCommand(
                Decision.IGNORED,
                reason="Wrong target component",
            )

        source = (
            message.get_srcSystem(),
            message.get_srcComponent(),
        )

        command = (
            message.command
            if kind == "COMMAND_LONG"
            else None
        )

        confirmation = (
            message.confirmation
            if kind == "COMMAND_LONG"
            else 0
        )

        def result(
            decision,
            operation=None,
            reason="",
        ):
            return DecodedCommand(
                decision=decision,
                operation=operation,
                source=source,
                command=command,
                confirmation=confirmation,
                requires_ack=kind == "COMMAND_LONG",
                reason=reason,
            )

        if not all(
            isinstance(value, int)
            and not isinstance(value, bool)
            and 1 <= value <= 255
            for value in source
        ):
            return result(
                Decision.DENIED,
                reason="Invalid command source",
            )

        M = self.constants

        def decode_mode(base, custom):

            if (
                not self._finite(base)
                or not self._finite(custom)
                or not 0 <= base <= 255
                or int(base) != base
                or not 0 <= custom <= 4294967295
                or int(custom) != custom
            ):
                return result(
                    Decision.DENIED,
                    reason="Invalid mode parameters",
                )

            if not (
                int(base)
                & M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            ):
                return result(
                    Decision.UNSUPPORTED,
                    reason="Custom mode flag required",
                )

            modes = {
                4: Operation.HOLD,
                10: Operation.AUTO,
            }

            operation = modes.get(int(custom))

            if operation is None:
                return result(
                    Decision.UNSUPPORTED,
                    reason="Unsupported advanced mode",
                )

            return result(
                Decision.VALID,
                operation,
            )

        if kind == "SET_MODE":
            return decode_mode(
                message.base_mode,
                message.custom_mode,
            )

        p1 = message.param1
        p2 = message.param2

        if command == M.MAV_CMD_COMPONENT_ARM_DISARM:

            if (
                not self._finite(p1)
                or not self._finite(p2)
                or p1 not in (0, 1)
            ):
                return result(
                    Decision.DENIED,
                    reason="Invalid arming parameters",
                )

            if p2 != 0:
                return result(
                    Decision.DENIED,
                    reason="Forced arming/disarming unsupported",
                )

            return result(
                Decision.VALID,
                Operation.ARM if p1 == 1
                else Operation.DISARM,
            )

        if command == M.MAV_CMD_MISSION_START:

            if (
                not self._finite(p1)
                or not self._finite(p2)
            ):
                return result(
                    Decision.DENIED,
                    reason="Invalid mission range",
                )

            # Initially support only the default full
            # mission request. No partial execution.
            if p1 != 0 or p2 != 0:
                return result(
                    Decision.UNSUPPORTED,
                    reason="Explicit mission range unsupported",
                )

            return result(
                Decision.VALID,
                Operation.START,
            )

        if command == M.MAV_CMD_DO_PAUSE_CONTINUE:

            if (
                not self._finite(p1)
                or p1 not in (0, 1)
            ):
                return result(
                    Decision.DENIED,
                    reason="Invalid pause/continue parameter",
                )

            return result(
                Decision.VALID,
                Operation.PAUSE if p1 == 0
                else Operation.RESUME,
            )

        if command == M.MAV_CMD_DO_SET_MODE:
            return decode_mode(p1, p2)

        if command == M.MAV_CMD_DO_FLIGHTTERMINATION:

            if not self._finite(p1) or p1 != 1:
                return result(
                    Decision.DENIED,
                    reason="Invalid termination request",
                )

            return result(
                Decision.VALID,
                Operation.ABORT,
            )

        return result(
            Decision.UNSUPPORTED,
            reason="Unsupported advanced command",
        )
