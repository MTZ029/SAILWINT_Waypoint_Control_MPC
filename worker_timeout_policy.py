
"""Simulation-only asynchronous worker timeout policy."""

from dataclasses import dataclass
from time import perf_counter
import math


def validate_number(name, value, minimum=0.):
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        or value < minimum
    ):
        raise ValueError(f"Invalid {name}")

    return float(value)


@dataclass(frozen=True)
class WorkerTimeoutParameters:

    hard_timeout_s: float = 40.
    retry_delay_s: float = 2.
    maximum_consecutive_recoveries: int = 3

    def __post_init__(self):

        validate_number(
            "worker timeout",
            self.hard_timeout_s
        )

        validate_number(
            "retry delay",
            self.retry_delay_s
        )

        if self.hard_timeout_s <= 0:
            raise ValueError(
                "Worker timeout must be positive"
            )

        if self.retry_delay_s <= 0:
            raise ValueError(
                "Retry delay must be positive"
            )

        if (
            type(self.maximum_consecutive_recoveries)
            is not int
            or self.maximum_consecutive_recoveries < 1
        ):
            raise ValueError(
                "Invalid recovery limit"
            )


class WorkerWatchdog:

    def __init__(
        self,
        parameters=WorkerTimeoutParameters(),
        clock=perf_counter
    ):

        if not isinstance(
            parameters,
            WorkerTimeoutParameters
        ):
            raise TypeError("Invalid timeout parameters")

        if not callable(clock):
            raise TypeError("Invalid clock")

        self.parameters = parameters
        self.clock = clock

        self.request_id = None
        self.started_at = None
        self.last_clock = None

        self.retry_at = None

        self.consecutive_failures = 0
        self.total_failures = 0
        self.total_timeouts = 0
        self.total_completions = 0

    def _now(self):

        now = validate_number(
            "monotonic clock",
            self.clock()
        )

        if (
            self.last_clock is not None
            and now < self.last_clock
        ):
            raise RuntimeError(
                "Monotonic clock moved backwards"
            )

        self.last_clock = now

        return now

    @property
    def busy(self):

        return self.request_id is not None

    @property
    def recovery_exhausted(self):

        return (
            self.consecutive_failures
            >= self.parameters.maximum_consecutive_recoveries
        )

    def can_submit(self):

        now = self._now()

        return (
            not self.busy
            and not self.recovery_exhausted
            and (
                self.retry_at is None
                or now >= self.retry_at
            )
        )

    def start(self, request_id):

        if (
            type(request_id) is not int
            or request_id < 1
        ):
            raise ValueError("Invalid request identity")

        if not self.can_submit():
            raise RuntimeError(
                "Worker unavailable"
            )

        self.started_at = self._now()
        self.request_id = request_id

    def elapsed(self):

        if not self.busy:
            return None

        return self._now() - self.started_at

    def timed_out(self):

        elapsed = self.elapsed()

        return (
            elapsed is not None
            and elapsed >= self.parameters.hard_timeout_s
        )

    def _check_identity(self, request_id):

        if (
            not self.busy
            or type(request_id) is not int
            or request_id != self.request_id
        ):
            raise RuntimeError(
                "Worker request identity mismatch"
            )

    def _clear_request(self):

        self.request_id = None
        self.started_at = None

    def complete(self, request_id):

        self._check_identity(request_id)

        elapsed = self.elapsed()

        self.total_completions += 1
        self.consecutive_failures = 0
        self.retry_at = None

        self._clear_request()

        return elapsed

    def fail(self, request_id, timed_out=False):

        self._check_identity(request_id)

        if type(timed_out) is not bool:
            raise ValueError("Invalid timeout status")

        now = self._now()
        elapsed = now - self.started_at

        if (
            timed_out
            and elapsed < self.parameters.hard_timeout_s
        ):
            raise RuntimeError(
                "Timeout threshold not reached"
            )

        self.total_failures += 1
        self.consecutive_failures += 1

        if timed_out:
            self.total_timeouts += 1

        self.retry_at = (
            now + self.parameters.retry_delay_s
        )

        self._clear_request()

        return elapsed

    def get_summary(self):

        return dict(
            busy=self.busy,
            request_id=self.request_id,
            elapsed_s=self.elapsed(),
            hard_timeout_s=(
                self.parameters.hard_timeout_s
            ),
            retry_at=self.retry_at,
            consecutive_failures=(
                self.consecutive_failures
            ),
            total_failures=self.total_failures,
            total_timeouts=self.total_timeouts,
            total_completions=self.total_completions,
            recovery_exhausted=(
                self.recovery_exhausted
            )
        )
