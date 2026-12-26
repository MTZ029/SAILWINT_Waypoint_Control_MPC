
"""Deterministic worker watchdog tests."""

from worker_timeout_policy import (
    WorkerTimeoutParameters,
    WorkerWatchdog
)


class FakeClock:

    def __init__(self):
        self.time = 0.

    def __call__(self):
        return self.time

    def advance(self, seconds):
        self.time += seconds


def check(name, condition):

    assert condition, name
    print(name + ": PASSED")


def expect_error(name, function):

    try:
        function()

    except (ValueError, RuntimeError, TypeError):
        print(name + ": PASSED")

    else:
        raise AssertionError(name)


def main():

    clock = FakeClock()

    watchdog = WorkerWatchdog(clock=clock)

    check(
        "Initial worker availability",
        watchdog.can_submit()
        and not watchdog.busy
    )

    watchdog.start(1)

    check(
        "Request tracking",
        watchdog.busy
        and watchdog.request_id == 1
    )

    expect_error(
        "Overlapping request rejected",
        lambda: watchdog.start(2)
    )

    clock.advance(15.)

    check(
        "Prediction horizon is not a worker timeout",
        not watchdog.timed_out()
    )

    clock.advance(10.)

    check(
        "Maximum adaptive horizon is not a timeout",
        not watchdog.timed_out()
    )

    clock.advance(14.999)

    check(
        "No premature timeout",
        not watchdog.timed_out()
    )

    expect_error(
        "Premature timeout declaration rejected",
        lambda: watchdog.fail(1, timed_out=True)
    )

    clock.time = 40.

    check(
        "Exact hard timeout detected",
        watchdog.timed_out()
    )

    expect_error(
        "Incorrect completion identity rejected",
        lambda: watchdog.complete(99)
    )

    expect_error(
        "Incorrect failure identity rejected",
        lambda: watchdog.fail(99)
    )

    elapsed = watchdog.fail(
        1,
        timed_out=True
    )

    check(
        "Timed-out request recorded",
        elapsed == 40.
        and watchdog.total_timeouts == 1
        and watchdog.total_failures == 1
        and not watchdog.busy
    )

    check(
        "Retry cooldown enforced",
        not watchdog.can_submit()
    )

    clock.advance(1.999)

    check(
        "Premature retry prevented",
        not watchdog.can_submit()
    )

    clock.time = 42.

    check(
        "Retry allowed at cooldown boundary",
        watchdog.can_submit()
    )

    watchdog.start(2)

    clock.advance(5.)

    elapsed = watchdog.complete(2)

    check(
        "Successful completion recorded",
        elapsed == 5.
        and watchdog.total_completions == 1
    )

    check(
        "Successful completion resets failure streak",
        watchdog.consecutive_failures == 0
        and watchdog.can_submit()
    )

    check(
        "Historical timeout count preserved",
        watchdog.total_timeouts == 1
    )

    # Repeated failure protection.

    clock = FakeClock()

    watchdog = WorkerWatchdog(clock=clock)

    for request_id in (1, 2, 3):

        watchdog.start(request_id)

        clock.advance(1.)

        watchdog.fail(request_id)

        clock.advance(2.)

    check(
        "Consecutive failure limit enforced",
        watchdog.recovery_exhausted
        and not watchdog.can_submit()
        and watchdog.consecutive_failures == 3
    )

    expect_error(
        "Submission after recovery exhaustion rejected",
        lambda: watchdog.start(4)
    )

    check(
        "Ordinary failures distinguished from timeouts",
        watchdog.total_failures == 3
        and watchdog.total_timeouts == 0
    )

    # Input validation.

    invalid_parameters = (
        dict(hard_timeout_s=0.),
        dict(hard_timeout_s=-1.),
        dict(hard_timeout_s=float("inf")),
        dict(hard_timeout_s=float("nan")),
        dict(hard_timeout_s=True),
        dict(retry_delay_s=-1.),
        dict(retry_delay_s=0.),
        dict(maximum_consecutive_recoveries=0),
        dict(maximum_consecutive_recoveries=2.5),
        dict(maximum_consecutive_recoveries=True)
    )

    for settings in invalid_parameters:

        expect_error(
            f"Invalid parameters {settings}",
            lambda: WorkerTimeoutParameters(
                **settings
            )
        )

    clock = FakeClock()

    watchdog = WorkerWatchdog(clock=clock)

    for invalid_id in (0, -1, True, 1.5):

        expect_error(
            f"Invalid request ID {invalid_id}",
            lambda: watchdog.start(invalid_id)
        )

    watchdog.start(1)

    clock.advance(5.)

    watchdog.elapsed()

    clock.time = 4.

    expect_error(
        "Backwards clock rejected",
        watchdog.elapsed
    )

    clock = FakeClock()

    watchdog = WorkerWatchdog(clock=clock)

    watchdog.start(1)

    clock.time = float("nan")

    expect_error(
        "Nonfinite clock rejected",
        watchdog.elapsed
    )

    print(
        "\nALL WORKER TIMEOUT POLICY TESTS PASSED"
    )


if __name__ == "__main__":
    main()
