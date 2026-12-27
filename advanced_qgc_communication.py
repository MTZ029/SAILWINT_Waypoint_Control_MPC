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
    ):
        if type(maximum_messages) is not int or maximum_messages <= 0:
            raise ValueError("Invalid message budget")

        self.connection = connection
        self.receiver = receiver
        self.coordinator = coordinator
        self.maximum_messages = maximum_messages
        self.clock = clock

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
        if not self.ready:
            raise RuntimeError("Mission not eligible for START")

        return self.coordinator.start()

    def step(self):
        """Process a bounded message batch and advance the coordinator."""
        if self.closed:
            return self.coordinator.status

        started = self.clock()
        processed = 0

        try:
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

                    if self.receiver.handle_message(message):
                        self.messages_handled += 1
                    else:
                        self.messages_unhandled += 1

                if processed == self.maximum_messages:
                    self.budget_exhaustions += 1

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

            if self.closing and status == "CLOSED":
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
        }
