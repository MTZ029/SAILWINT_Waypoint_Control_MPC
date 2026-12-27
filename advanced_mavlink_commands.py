"""Simulation-only MAVLink command transport adapter.

Uses the existing communication socket and command manager.
Does not receive packets independently or advance the backend.
"""

from advanced_command_protocol import (
    AdvancedCommandDecoder,
    Decision,
    Operation,
)

from advanced_command_manager import (
    AdvancedCommandManager,
    CommandResult,
    Outcome,
)


class AdvancedMAVLinkCommands:

    def __init__(
        self,
        connection,
        receiver,
        coordinator,
        constants,
        *,
        system_id=42,
        component_id=1,
        enable_termination=False,
    ):

        if type(enable_termination) is not bool:
            raise ValueError("Invalid termination setting")

        self.connection = connection
        self.receiver = receiver
        self.coordinator = coordinator
        self.constants = constants

        self.enable_termination = enable_termination

        self.decoder = AdvancedCommandDecoder(
            constants,
            system_id=system_id,
            component_id=component_id,
        )

        self.manager = AdvancedCommandManager(
            coordinator,
            receiver,
        )

        self.messages = 0
        self.ignored = 0
        self.acks_sent = 0
        self.ack_errors = 0
        self.in_progress_acks = 0
        self.final_acks = 0
        self.no_ack_results = 0
        self.transport_fault = None

        self._result_codes = {
            Outcome.ACCEPTED:
                constants.MAV_RESULT_ACCEPTED,

            Outcome.DENIED:
                constants.MAV_RESULT_DENIED,

            Outcome.UNSUPPORTED:
                constants.MAV_RESULT_UNSUPPORTED,

            Outcome.FAILED:
                constants.MAV_RESULT_FAILED,

            Outcome.IN_PROGRESS:
                constants.MAV_RESULT_IN_PROGRESS,
        }

    @property
    def faulted(self):

        return (
            self.transport_fault is not None
            or self.manager.get_diagnostics()["fault"]
            is not None
        )

    @property
    def armed(self):

        return self.manager.armed and not self.faulted

    @property
    def pending_count(self):

        return self.manager.pending_count

    def _emit(self, result):

        if result is None:
            return

        request = result.request

        if not request.requires_ack:

            self.no_ack_results += 1
            return

        if (
            request.command is None
            or request.source is None
            or not all(
                type(value) is int and 1 <= value <= 255
                for value in request.source
            )
        ):

            self.no_ack_results += 1
            return

        target_system, target_component = request.source

        code = self._result_codes[result.outcome]

        progress = (
            255 if result.outcome == Outcome.IN_PROGRESS
            else 100 if result.outcome == Outcome.ACCEPTED
            else 0
        )

        try:

            self.connection.mav.command_ack_send(
                request.command,
                code,
                progress,
                0,
                target_system,
                target_component,
            )

        except Exception as exc:

            self.ack_errors += 1

            self.transport_fault = (
                f"COMMAND_ACK transmission failed: "
                f"{type(exc).__name__}: {exc}"
            )

            self.manager.request_shutdown()

            return

        self.acks_sent += 1

        if result.outcome == Outcome.IN_PROGRESS:
            self.in_progress_acks += 1
        else:
            self.final_acks += 1

    def handle_message(self, message):

        kind = message.get_type()

        if kind not in ("COMMAND_LONG", "SET_MODE"):
            return False

        self.messages += 1

        decoded = self.decoder.decode(message)

        if decoded.decision == Decision.IGNORED:

            self.ignored += 1
            return True

        if (
            decoded.decision == Decision.VALID
            and decoded.operation == Operation.ABORT
            and not self.enable_termination
        ):

            result = CommandResult(
                decoded,
                Outcome.UNSUPPORTED,
                self.coordinator.generation,
                "Termination mapping not enabled",
            )

        else:

            result = self.manager.handle(decoded)

        self._emit(result)

        return True

    def collect(self):

        """Collect confirmed backend outcomes without blocking."""

        results = self.manager.collect()

        for result in results:
            self._emit(result)

        return results

    def request_shutdown(self):

        self.manager.request_shutdown()

    def get_diagnostics(self):

        return {
            "simulation_only": True,
            "messages": self.messages,
            "ignored": self.ignored,
            "acks_sent": self.acks_sent,
            "ack_errors": self.ack_errors,
            "in_progress_acks": self.in_progress_acks,
            "final_acks": self.final_acks,
            "no_ack_results": self.no_ack_results,
            "transport_fault": self.transport_fault,
            "faulted": self.faulted,
            "termination_enabled": self.enable_termination,
            "manager": self.manager.get_diagnostics(),
        }
