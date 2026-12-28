"""Single-owner nonblocking communication service for advanced MPC."""

import math
import time


class AdvancedCommunication:

    def __init__(
        self,
        connection,
        receiver,
        coordinator,
        *,
        maximum_messages=64,
        clock=time.monotonic,
        command_handler=None,
        route_publisher=None,
        telemetry_publisher=None,
    ):
        if type(maximum_messages) is not int or maximum_messages <= 0:
            raise ValueError("Invalid message budget")

        self.connection = connection
        self.receiver = receiver
        self.coordinator = coordinator
        self.maximum_messages = maximum_messages
        self.clock = clock

        if command_handler is not None:
            if (
                command_handler.connection is not connection
                or command_handler.receiver is not receiver
                or command_handler.coordinator is not coordinator
            ):
                raise ValueError(
                    "Command handler must share service dependencies"
                )

        self.command_handler = command_handler

        self.telemetry_publisher = telemetry_publisher
        self.route_publisher = route_publisher
        self.route_fault = None
        self.route_errors = 0
        self.route_updates = 0
        self.route_last_result = None
        self.route_publisher_closed = False
        self._route_terminal_generation = None
        self.command_fault = None
        self.lifecycle_fault = None
        self.lifecycle_shutdowns = 0

        self.closing = False
        self.closed = False

        self.iterations = 0
        self.messages_received = 0
        self.messages_handled = 0
        self.messages_unhandled = 0
        self.budget_exhaustions = 0
        self.connection_interruptions = 0
        self.upload_timeouts = 0
        self._initial_upload_expirations = getattr(
            self.receiver, "total_upload_expirations", None
        )
        self.maximum_iteration_s = 0.0

    @property
    def ready(self):
        return (
            not self.closing
            and not self.closed
            and not self.receiver.receiving
            and self.coordinator.ready
        )

    def start(self):
        if self.command_handler is not None:
            raise RuntimeError(
                "Direct START disabled; use MAVLink command handler"
            )

        if not self.ready:
            raise RuntimeError("Mission not eligible for START")

        return self.coordinator.start()

    def _check_command_fault(self):
        handler = self.command_handler

        if handler is None or not handler.faulted:
            return False

        if self.command_fault is None:
            diagnostics = handler.get_diagnostics()
            self.command_fault = (
                diagnostics["transport_fault"]
                or diagnostics["manager"]["fault"]
                or "Command subsystem fault"
            )

        if not self.closing:
            self.request_shutdown()

        return True

    def _check_active_authorization(self):
        """Initiate shutdown if active execution loses authorization."""

        handler = self.command_handler

        if (
            handler is None
            or self.closing
            or self.closed
        ):
            return False

        active_states = (
            "STARTING", "RUNNING", "PAUSED"
        )

        state = self.coordinator.get_state()["status"]

        if (
            self.coordinator.status not in active_states
            and state not in active_states
        ):
            return False

        if handler.armed:
            return False

        # A current-generation priority ABORT may be
        # resolving an earlier execution failure.
        if handler.manager.abort_pending:
            return False

        self.lifecycle_fault = (
            "Active mission without command authorization: "
            f"coordinator={self.coordinator.status}, "
            f"backend={state}, "
            f"generation={self.coordinator.generation}"
        )

        if self.command_fault is None:
            self.command_fault = self.lifecycle_fault

        self.lifecycle_shutdowns += 1
        self.request_shutdown()

        return True

    def _record_route_error(self, reason):

        self.route_errors += 1
        self.route_fault = str(reason)

    def _update_route(self):

        publisher = self.route_publisher

        if publisher is None or self.route_publisher_closed:
            return

        try:

            coordinator = self.coordinator
            generation = coordinator.generation
            status = coordinator.status

            terminal_states = (
                "SUCCESS", "FAILED", "ABORTED",
                "ERROR", "CLOSING", "CLOSED",
            )

            active_states = ("RUNNING", "PAUSED")

            origin = None

            snapshot = {
                "simulation_only": True,
                "status": status,
            }

            if self.closing:

                snapshot["status"] = "CLOSING"

            elif status in terminal_states:

                self._route_terminal_generation = generation

            elif (
                coordinator.upload is None
                or coordinator.backend_generation != generation
            ):

                snapshot["status"] = (
                    "IDLE"
                    if coordinator.upload is None
                    else "REPLACING"
                )

            elif status in active_states:

                if self._route_terminal_generation == generation:

                    snapshot["status"] = "IDLE"

                else:

                    cached = coordinator.get_state()

                    cached_status = cached["status"]

                    if cached.get("simulation_only") is not True:
                        raise ValueError(
                            "Non-simulation route snapshot"
                        )

                    if cached_status in terminal_states:

                        self._route_terminal_generation = generation

                        snapshot["status"] = cached_status

                    elif cached_status == status:

                        snapshot = cached

                        origin = coordinator.upload.config.origin

                    else:

                        # Do not publish a cached route whose
                        # lifecycle disagrees with the coordinator.
                        snapshot["status"] = "IDLE"

            result = publisher.update(
                snapshot,
                generation,
                origin,
            )

            self.route_updates += 1
            self.route_last_result = result

            if result in ("FAILED", "INVALID", "STALE", "CLOSED"):

                self._record_route_error(
                    f"Route publisher returned {result}"
                )

        except Exception as exc:

            self._record_route_error(repr(exc))

    def _close_route_publisher(self):

        if (
            self.route_publisher is None
            or self.route_publisher_closed
        ):
            return

        try:

            self.route_publisher.close()

            self.route_publisher_closed = True

        except Exception as exc:

            self._record_route_error(repr(exc))

    def step(self):
        """Process a bounded message batch and advance the coordinator."""
        if self.closed:
            return self.coordinator.status

        started = self.clock()
        processed = 0

        try:
            self._check_command_fault()
            self._check_active_authorization()

            if not self.closing:

                for _ in range(self.maximum_messages):

                    try:
                        message = self.connection.recv_match(
                            blocking=False
                        )

                    except ConnectionResetError:
                        self.connection_interruptions += 1
                        break

                    if message is None:
                        break

                    processed += 1
                    self.messages_received += 1

                    handled = self.receiver.handle_message(message)

                    if (
                        not handled
                        and self.command_handler is not None
                    ):
                        handled = self.command_handler.handle_message(
                            message
                        )

                    if handled:
                        self.messages_handled += 1
                    else:
                        self.messages_unhandled += 1

                    if self._check_command_fault():
                        break

                    if self._check_active_authorization():
                        break

                if processed == self.maximum_messages:
                    self.budget_exhaustions += 1

                if not self.closing:
                    expired = self.receiver.tick()

                    if self._initial_upload_expirations is None:
                        if expired:
                            self.upload_timeouts += 1
                    else:
                        self.upload_timeouts = (
                            self.receiver.total_upload_expirations
                            - self._initial_upload_expirations
                        )

            status = self.coordinator.tick()

            if self.command_handler is not None:
                self.command_handler.collect()
                self._check_command_fault()

                if status == "ERROR" and not self.closing:
                    self.request_shutdown()

                self._check_active_authorization()

                if self.closing and status == "CLOSED":
                    if self.command_handler.pending_count:
                        if self.command_fault is None:
                            self.command_fault = (
                                "Backend closed with unresolved commands"
                            )
                        self._close_route_publisher()
                        return "ERROR"

            self._update_route()
            if self.telemetry_publisher is not None:
                self.telemetry_publisher.update(self.coordinator, self.command_handler, self.closing)

            if self.closing and status == "CLOSED":
                self._close_route_publisher()
                self.connection.close()
                self.closed = True

            return status

        finally:
            self.iterations += 1

            elapsed = self.clock() - started

            self.maximum_iteration_s = max(
                self.maximum_iteration_s,
                elapsed,
            )

    def request_shutdown(self):
        if self.closed:
            return

        self.closing = True

        self._close_route_publisher()

        if self.command_handler is not None:
            self.command_handler.request_shutdown()

        self.coordinator.close()

    def shutdown(self, timeout=5.0, period=0.01):
        """Drive shutdown until confirmed or the waiting budget expires."""
        if isinstance(timeout, bool) or isinstance(period, bool):
            raise ValueError("Invalid shutdown timing")

        timeout = float(timeout)
        period = float(period)

        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("Invalid shutdown timeout")

        if not math.isfinite(period) or period <= 0:
            raise ValueError("Invalid shutdown period")

        if self.closed:
            return True

        self.request_shutdown()

        deadline = self.clock() + timeout

        while True:
            status = self.step()

            if self.closed:
                return True

            if status == "ERROR":
                return False

            remaining = deadline - self.clock()

            if remaining <= 0:
                return False

            time.sleep(min(period, remaining))

    def get_diagnostics(self):
        return {
            "simulation_only": True,
            "closing": self.closing,
            "closed": self.closed,
            "iterations": self.iterations,
            "messages_received": self.messages_received,
            "messages_handled": self.messages_handled,
            "messages_unhandled": self.messages_unhandled,
            "budget_exhaustions": self.budget_exhaustions,
            "connection_interruptions": self.connection_interruptions,
            "upload_timeouts": self.upload_timeouts,
            "maximum_iteration_s": self.maximum_iteration_s,
            "command_handler_enabled": self.command_handler is not None,
            "command_fault": self.command_fault,
            "lifecycle_fault": self.lifecycle_fault,
            "lifecycle_shutdowns": self.lifecycle_shutdowns,
            "route_publisher_enabled": self.route_publisher is not None,
            "route_publisher_closed": self.route_publisher_closed,
            "route_fault": self.route_fault,
            "route_errors": self.route_errors,
            "route_updates": self.route_updates,
            "route_last_result": self.route_last_result,
            "commands": (
                self.command_handler.get_diagnostics()
                if self.command_handler is not None
                else None
            ),
        }
