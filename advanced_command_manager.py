"""Simulation-only command authorization and result correlation.

Single communication-thread owner. No sockets, threads,
blocking waits or numerical model modifications.
"""

import math
import time

from collections import OrderedDict
from dataclasses import dataclass
from enum import Enum

from advanced_command_protocol import (
    DecodedCommand,
    Decision,
    Operation,
)


class Outcome(str, Enum):
    ACCEPTED = "ACCEPTED"
    DENIED = "DENIED"
    UNSUPPORTED = "UNSUPPORTED"
    FAILED = "FAILED"
    IN_PROGRESS = "IN_PROGRESS"


@dataclass(frozen=True)
class CommandResult:
    request: DecodedCommand
    outcome: Outcome
    generation: int
    reason: str = ""


@dataclass(frozen=True)
class PendingCommand:
    request: DecodedCommand
    backend_command: str
    generation: int


class AdvancedCommandManager:

    TERMINAL = {
        "IDLE", "SUCCESS", "FAILED", "ABORTED",
        "ERROR", "CLOSING", "CLOSED",
        "REPLACING", "CLEARING", "RETIRING",
    }

    def __init__(
        self,
        coordinator,
        receiver,
        *,
        clock=time.monotonic,
        replay_window=10.0,
        maximum_replay_entries=128,
    ):

        if not callable(clock):
            raise ValueError("Invalid replay clock")

        if (
            isinstance(replay_window, bool)
            or not isinstance(replay_window, (int, float))
            or not math.isfinite(replay_window)
            or replay_window <= 0
        ):
            raise ValueError("Invalid replay window")

        if (
            type(maximum_replay_entries) is not int
            or maximum_replay_entries <= 0
        ):
            raise ValueError("Invalid replay capacity")

        self._clock = clock
        self._replay_window = float(replay_window)
        self._maximum_replay_entries = maximum_replay_entries

        self._replay = OrderedDict()
        self._replay_generation = coordinator.generation

        self.replay_hits = 0
        self.replay_rejections = 0
        self.replay_expirations = 0
        self.replay_evictions = 0
        self.replay_invalidations = 0

        self.coordinator = coordinator
        self.receiver = receiver

        self._armed_generation = None
        self._armed_source = None

        self._pending = {}
        self._closing = False
        self._fault = None

        self.submitted = 0
        self.completed = 0
        self.rejected = 0
        self.duplicates = 0
        self.correlation_errors = 0

    @staticmethod
    def _replay_key(request, generation):

        return (
            generation,
            request.source,
            request.command,
            request.operation,
            request.requires_ack,
        )

    def _invalidate_replay(self):

        self.replay_invalidations += len(self._replay)
        self._replay.clear()

    def _prune_replay(self):

        now = self._clock()

        for key, entry in tuple(self._replay.items()):

            expires, _ = entry

            if now >= expires:

                del self._replay[key]
                self.replay_expirations += 1

    def _remember(self, result):

        if (
            result is None
            or not result.request.requires_ack
            or result.outcome not in (
                Outcome.ACCEPTED,
                Outcome.FAILED,
            )
            or result.generation != self.coordinator.generation
            or self._closing
            or self._fault is not None
        ):
            return

        self._prune_replay()

        key = self._replay_key(
            result.request,
            result.generation,
        )

        self._replay.pop(key, None)

        self._replay[key] = (
            self._clock() + self._replay_window,
            result,
        )

        while len(self._replay) > self._maximum_replay_entries:

            self._replay.popitem(last=False)
            self.replay_evictions += 1

    def _completed_retry(self, request):

        c = self.coordinator

        key = self._replay_key(
            request,
            c.generation,
        )

        entry = self._replay.get(key)

        if entry is not None:

            _, previous = entry

            state = c.get_state()["status"]

            applicable = (
                not self._pending
                and not self.receiver.receiving
                and c.upload is not None
                and c.backend_generation == c.generation
            )

            if previous.outcome == Outcome.ACCEPTED:

                operation = request.operation

                if operation == Operation.ARM:

                    applicable = (
                        applicable
                        and self._authorized(request)
                        and state in (
                            "READY", "RUNNING", "PAUSED"
                        )
                    )

                elif operation == Operation.DISARM:

                    applicable = (
                        applicable
                        and not self.armed
                        and state == "READY"
                    )

                elif operation in (
                    Operation.START,
                    Operation.RESUME,
                    Operation.AUTO,
                ):

                    applicable = (
                        applicable
                        and self._authorized(request)
                        and state == "RUNNING"
                    )

                elif operation in (
                    Operation.PAUSE,
                    Operation.HOLD,
                ):

                    applicable = (
                        applicable
                        and self._authorized(request)
                        and state == "PAUSED"
                    )

                elif operation == Operation.ABORT:

                    applicable = (
                        applicable
                        and not self.armed
                        and state == "ABORTED"
                    )

                else:
                    applicable = False

            if applicable:

                self.replay_hits += 1

                return CommandResult(
                    request,
                    previous.outcome,
                    previous.generation,
                    previous.reason,
                )

        self.replay_rejections += 1

        return self._result(
            request,
            Outcome.DENIED,
            "Unknown, expired or superseded retransmission",
        )

    def _disarm(self):

        self._armed_generation = None
        self._armed_source = None

    def synchronize(self):

        c = self.coordinator

        if self._replay_generation != c.generation:

            self._invalidate_replay()
            self._replay_generation = c.generation

        if (
            self._closing
            or self._fault is not None
            or c.upload is None
            or c.backend_generation != c.generation
            or c.status in (
                "ERROR", "CLOSING", "CLOSED",
                "REPLACING", "CLEARING", "RETIRING",
            )
        ):
            self._invalidate_replay()

        self._prune_replay()

        if (
            self._closing
            or self._fault is not None
            or c.status in self.TERMINAL
            or c.get_state()["status"] in self.TERMINAL
            or c.upload is None
            or c.generation != self._armed_generation
            or c.backend_generation != c.generation
        ):
            self._disarm()

    @property
    def armed(self):

        self.synchronize()
        return self._armed_generation is not None

    @property
    def pending_count(self):

        return len(self._pending)

    @property
    def abort_pending(self):
        """Whether current-generation cancellation is unresolved."""

        pending = self._pending.get("abort")

        return (
            pending is not None
            and pending.generation == self.coordinator.generation
            and not self._closing
            and self._fault is None
        )

    def _result(self, request, outcome, reason=""):

        if outcome in (
            Outcome.DENIED,
            Outcome.UNSUPPORTED,
            Outcome.FAILED,
        ):
            self.rejected += 1

        return CommandResult(
            request,
            outcome,
            self.coordinator.generation,
            reason,
        )

    def _authorized(self, request):

        return (
            self.armed
            and request.source == self._armed_source
        )

    def handle(self, request):

        if not isinstance(request, DecodedCommand):
            raise TypeError("Expected DecodedCommand")

        if request.decision == Decision.IGNORED:
            return None

        if request.decision == Decision.DENIED:
            return self._result(
                request, Outcome.DENIED, request.reason
            )

        if request.decision == Decision.UNSUPPORTED:
            return self._result(
                request, Outcome.UNSUPPORTED, request.reason
            )

        self.synchronize()

        c = self.coordinator
        operation = request.operation
        state = c.get_state()["status"]

        def deny(reason):
            return self._result(
                request, Outcome.DENIED, reason
            )

        def accept(reason=""):
            return self._result(
                request, Outcome.ACCEPTED, reason
            )

        if self._closing or self._fault is not None:
            return deny("Command manager unavailable")

        if c.status in ("ERROR", "CLOSING", "CLOSED"):
            return deny("Coordinator unavailable")

        # A retry may recover an existing transaction,
        # but must never initiate a new backend operation.
        if request.requires_ack and request.confirmation > 0:

            key = self._replay_key(request, c.generation)

            for pending in self._pending.values():

                if key == self._replay_key(
                    pending.request,
                    pending.generation,
                ):

                    self.duplicates += 1

                    return self._result(
                        request,
                        Outcome.IN_PROGRESS,
                        "Matching command already pending",
                    )

            return self._completed_retry(request)

        if operation == Operation.ARM:

            if self._pending or self.receiver.receiving:
                return deny("Transaction pending")

            if not c.ready:
                return deny("Mission not ready")

            if self.armed:
                if not self._authorized(request):
                    return deny("Different arming source")

                result = accept("Already armed")
                self._remember(result)
                return result

            self._invalidate_replay()

            self._armed_generation = c.generation
            self._armed_source = request.source

            result = accept("Simulation authorization granted")
            self._remember(result)
            return result

        if operation == Operation.DISARM:

            if self._pending:
                return deny("Execution command pending")

            if state in ("STARTING", "RUNNING", "PAUSED"):
                return deny("Abort active mission before disarming")

            if self.armed and not self._authorized(request):
                return deny("Different arming source")

            self._invalidate_replay()
            self._disarm()

            result = accept("Simulation authorization removed")
            self._remember(result)
            return result

        mapping = {
            Operation.START: "start",
            Operation.PAUSE: "pause",
            Operation.HOLD: "pause",
            Operation.RESUME: "resume",
            Operation.AUTO: "resume",
            Operation.ABORT: "abort",
        }

        backend = mapping.get(operation)

        if backend is None:
            return deny("Unknown operation")

        existing = self._pending.get(backend)

        if existing is not None:

            original = existing.request

            if (
                existing.generation == c.generation
                and original.source == request.source
                and original.operation == request.operation
                and original.command == request.command
                and original.requires_ack == request.requires_ack
            ):
                self.duplicates += 1

                return self._result(
                    request,
                    Outcome.IN_PROGRESS,
                    "Matching command already pending",
                )

            return deny("Conflicting command pending")

        if operation != Operation.ABORT:

            if self._pending:
                return deny("Execution command pending")

            if self.receiver.receiving:
                return deny("Mission upload pending")

            if not self._authorized(request):
                return deny("Current mission not authorized")

        if backend == "start" and not c.ready:
            return deny("Mission not ready")

        if backend == "pause" and state != "RUNNING":
            return deny("Mission not running")

        if backend == "resume" and state != "PAUSED":
            return deny("Mission not paused")

        if backend == "abort":

            # Cancellation is intentionally available without
            # arming, including during mission preparation.
            # An armed mission retains its source ownership.
            if self.armed and not self._authorized(request):
                return deny("Different arming source")

            if state not in (
                "PREPARING", "READY", "STARTING",
                "RUNNING", "PAUSED",
            ):
                return deny("No cancellable mission")

        generation = c.generation

        try:
            queued = getattr(c, backend)()

        except (RuntimeError, ValueError, TypeError) as exc:
            return deny(str(exc))

        if queued is not True:
            return deny("Coordinator rejected command")

        # A newly queued operation supersedes older
        # completed transaction outcomes.
        self._invalidate_replay()

        self._pending[backend] = PendingCommand(
            request,
            backend,
            generation,
        )

        self.submitted += 1

        return self._result(
            request,
            Outcome.IN_PROGRESS,
            "Queued; execution not yet confirmed",
        )

    def collect(self):

        """Drain coordinator results without blocking."""

        results = []
        c = self.coordinator

        while True:

            raw = c.collect_command_result()

            if raw is None:
                break

            name = raw.get("command")
            pending = self._pending.get(name)

            if (
                pending is None
                or raw.get("generation") != pending.generation
            ):
                self.correlation_errors += 1
                self._fault = "Unmatched backend command result"
                self._disarm()
                continue

            del self._pending[name]

            accepted = (
                raw.get("accepted") is True
                and not raw.get("error")
                and pending.generation == c.generation
                and self._fault is None
            )

            if accepted:

                outcome = Outcome.ACCEPTED
                reason = ""

            else:

                outcome = Outcome.FAILED
                reason = (
                    raw.get("error")
                    or "Stale or unconfirmed execution result"
                )

            if name == "abort" or not accepted:
                self._disarm()

            self.completed += 1

            results.append(
                CommandResult(
                    pending.request,
                    outcome,
                    pending.generation,
                    str(reason),
                )
            )

        if self._fault is not None:

            # Fail closed. Never attribute an unmatched
            # completion to another command or generation.
            for pending in self._pending.values():

                results.append(
                    CommandResult(
                        pending.request,
                        Outcome.FAILED,
                        pending.generation,
                        self._fault,
                    )
                )

                self.completed += 1

            self._pending.clear()

        self.synchronize()

        if not self._closing and self._fault is None:

            for result in results:

                # Priority ABORT may coexist with START.
                # Do not retain a superseded START result.
                if (
                    result.request.operation != Operation.ABORT
                    and (
                        "abort" in self._pending
                        or any(
                            item.request.operation == Operation.ABORT
                            for item in results
                        )
                    )
                ):
                    continue

                self._remember(result)

        return results

    def request_shutdown(self):

        self._closing = True
        self._invalidate_replay()
        self._disarm()

    def get_diagnostics(self):

        return {
            "simulation_only": True,
            "armed": self.armed,
            "armed_generation": self._armed_generation,
            "armed_source": self._armed_source,
            "pending_count": self.pending_count,
            "abort_pending": self.abort_pending,
            "submitted": self.submitted,
            "completed": self.completed,
            "rejected": self.rejected,
            "duplicates": self.duplicates,
            "correlation_errors": self.correlation_errors,
            "replay_entries": len(self._replay),
            "replay_window": self._replay_window,
            "maximum_replay_entries": self._maximum_replay_entries,
            "replay_hits": self.replay_hits,
            "replay_rejections": self.replay_rejections,
            "replay_expirations": self.replay_expirations,
            "replay_evictions": self.replay_evictions,
            "replay_invalidations": self.replay_invalidations,
            "closing": self._closing,
            "fault": self._fault,
        }
