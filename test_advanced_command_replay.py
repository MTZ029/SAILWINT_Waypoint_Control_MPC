'''Deterministic completed command replay validation.'''

import test_advanced_command_manager as base

from test_advanced_command_manager import (
    Coordinator,
    Receiver,
    request,
    check,
    expect,
    OWNER,
    FOREIGN,
    Operation,
    Outcome,
)

from advanced_command_manager import (
    AdvancedCommandManager,
)


class Clock:

    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def fixture(**settings):

    c = Coordinator()
    r = Receiver()
    clock = Clock()

    m = AdvancedCommandManager(
        c,
        r,
        clock=clock,
        **settings,
    )

    return c, r, m, clock


def send(
    m,
    operation,
    outcome,
    confirmation=0,
    source=OWNER,
    requires_ack=True,
):

    result = m.handle(
        request(
            operation,
            source=source,
            confirmation=confirmation,
            requires_ack=requires_ack,
        )
    )

    expect(
        result,
        outcome,
        f"{operation.value} confirmation={confirmation}",
    )

    return result


def arm(m):

    send(m, Operation.ARM, Outcome.ACCEPTED)

    check(m.armed, "Authorization established")


def complete(
    c,
    m,
    operation,
    backend,
    requires_ack=True,
):

    send(
        m,
        operation,
        Outcome.IN_PROGRESS,
        requires_ack=requires_ack,
    )

    c.finish(backend)

    results = m.collect()

    check(len(results) == 1, "Exactly one completion")

    expect(
        results[0],
        Outcome.ACCEPTED,
        "Backend operation confirmed",
    )

    check(
        results[0].request.operation == operation,
        "Original operation preserved",
    )

    check(
        results[0].request.requires_ack == requires_ack,
        "ACK metadata preserved",
    )

    check(m.pending_count == 0, "Pending entry released")

    return results[0]


def running(**settings):

    c, r, m, clock = fixture(**settings)

    arm(m)

    complete(c, m, Operation.START, "start")

    return c, r, m, clock


def retry(
    c,
    m,
    operation,
    outcome,
    confirmation=1,
    source=OWNER,
):

    before = list(c.calls)
    submitted = m.submitted
    completed = m.completed
    pending = m.pending_count
    original_state = c.state

    result = send(
        m,
        operation,
        outcome,
        confirmation=confirmation,
        source=source,
    )

    check(c.calls == before, "Retry never dispatched")
    check(m.submitted == submitted, "Submission count unchanged")
    check(m.completed == completed, "Completion count unchanged")
    check(m.pending_count == pending, "Pending count unchanged")
    check(c.state == original_state, "Backend state unchanged")
    check(result.request.source == source, "Retry sender preserved")

    return result


def main():

    print("\nA: Completed ARM retransmission")

    c, r, m, clock = fixture()

    arm(m)

    retry(c, m, Operation.ARM, Outcome.ACCEPTED)

    check(m.armed, "ARM authorization preserved")

    check(
        m.get_diagnostics()["replay_hits"] == 1,
        "ARM replay counted",
    )


    print("\nB: Completed START retransmission")

    c, r, m, clock = running()

    for confirmation in (1, 2, 255):

        retry(
            c,
            m,
            Operation.START,
            Outcome.ACCEPTED,
            confirmation=confirmation,
        )

    check(c.calls == ["start"], "START executed once")

    check(
        m.get_diagnostics()["replay_hits"] == 3,
        "All START replays counted",
    )

    send(m, Operation.START, Outcome.DENIED)

    check(c.calls == ["start"], "Fresh duplicate START denied")


    print("\nC: Completed PAUSE retransmission")

    c, r, m, clock = running()

    complete(c, m, Operation.PAUSE, "pause")

    retry(c, m, Operation.PAUSE, Outcome.ACCEPTED)

    check(c.state == "PAUSED", "PAUSED state retained")


    print("\nD: Completed RESUME retransmission")

    c, r, m, clock = running()

    complete(c, m, Operation.PAUSE, "pause")

    complete(c, m, Operation.RESUME, "resume")

    retry(c, m, Operation.RESUME, Outcome.ACCEPTED)

    check(c.state == "RUNNING", "RUNNING state retained")


    print("\nE: Completed ABORT retransmission")

    c, r, m, clock = running()

    complete(c, m, Operation.ABORT, "abort")

    check(not m.armed, "ABORT revokes authorization")

    retry(c, m, Operation.ABORT, Outcome.ACCEPTED)

    check(c.state == "ABORTED", "ABORTED state retained")

    check(c.calls == ["start", "abort"], "ABORT executed once")


    print("\nF: Old PAUSE after RESUME")

    c, r, m, clock = running()

    complete(c, m, Operation.PAUSE, "pause")

    complete(c, m, Operation.RESUME, "resume")

    retry(c, m, Operation.PAUSE, Outcome.DENIED)

    check(
        c.calls == ["start", "pause", "resume"],
        "Delayed PAUSE did not execute",
    )


    print("\nG: Old RESUME after PAUSE")

    c, r, m, clock = running()

    complete(c, m, Operation.PAUSE, "pause")

    complete(c, m, Operation.RESUME, "resume")

    complete(c, m, Operation.PAUSE, "pause")

    retry(c, m, Operation.RESUME, Outcome.DENIED)

    check(c.state == "PAUSED", "Old RESUME cannot change state")


    print("\nH: Legitimate repeated command cycles")

    c, r, m, clock = running()

    for index in range(3):

        complete(c, m, Operation.PAUSE, "pause")

        retry(c, m, Operation.PAUSE, Outcome.ACCEPTED)

        complete(c, m, Operation.RESUME, "resume")

        retry(c, m, Operation.RESUME, Outcome.ACCEPTED)

        print("Completed legitimate cycle:", index + 1)

    check(
        c.calls == ["start"] + ["pause", "resume"] * 3,
        "All fresh commands executed exactly once",
    )

    check(m.submitted == 7, "Seven backend submissions")

    check(m.completed == 7, "Seven backend completions")


    print("\nI: Foreign sender replay")

    c, r, m, clock = running()

    retry(
        c,
        m,
        Operation.START,
        Outcome.DENIED,
        source=FOREIGN,
    )

    check(m.armed, "Original owner authorization retained")

    retry(c, m, Operation.START, Outcome.ACCEPTED)


    print("\nJ: Replacement followed by fresh ARM")

    c, r, m, clock = running()

    complete(c, m, Operation.ABORT, "abort")

    c.generation += 1
    c.backend_generation = c.generation
    c.upload = object()
    c.status = c.state = "READY"

    check(not m.armed, "New generation initially disarmed")

    arm(m)

    retry(c, m, Operation.START, Outcome.DENIED)

    retry(c, m, Operation.ABORT, Outcome.DENIED)

    check(c.state == "READY", "Replacement mission protected")

    complete(c, m, Operation.START, "start")

    check(
        c.calls == ["start", "abort", "start"],
        "Fresh START allowed for replacement mission",
    )


    print("\nK: Deterministic replay expiration")

    c, r, m, clock = running(replay_window=10.0)

    clock.advance(9.999)

    retry(c, m, Operation.START, Outcome.ACCEPTED)

    clock.now = 110.0

    retry(c, m, Operation.START, Outcome.DENIED)

    diagnostics = m.get_diagnostics()

    check(
        diagnostics["replay_expirations"] == 1,
        "Replay expired at original deadline",
    )

    check(
        diagnostics["replay_entries"] == 0,
        "Expired cache entry removed",
    )

    check(
        diagnostics["replay_hits"] == 1,
        "Replay does not extend lifetime",
    )


    print("\nL: Unknown retransmissions")

    c, r, m, clock = fixture()

    retry(c, m, Operation.ARM, Outcome.DENIED)

    retry(c, m, Operation.START, Outcome.DENIED)

    retry(c, m, Operation.ABORT, Outcome.DENIED)

    check(not m.armed, "Unknown retry cannot arm")

    arm(m)

    retry(c, m, Operation.START, Outcome.DENIED)

    retry(c, m, Operation.ABORT, Outcome.DENIED)

    check(c.calls == [], "Unknown retries cannot execute")

    complete(c, m, Operation.START, "start")

    retry(c, m, Operation.PAUSE, Outcome.DENIED)


    print("\nM: Pending retransmissions")

    c, r, m, clock = fixture()

    arm(m)

    send(m, Operation.START, Outcome.IN_PROGRESS)

    for confirmation in (0, 1, 2):

        retry(
            c,
            m,
            Operation.START,
            Outcome.IN_PROGRESS,
            confirmation=confirmation,
        )

    check(m.pending_count == 1, "Single pending transaction")

    check(m.duplicates == 3, "Pending retries counted")

    check(m.collect() == [], "No premature completion")

    c.finish("start")

    results = m.collect()

    check(len(results) == 1, "One original completion")

    expect(results[0], Outcome.ACCEPTED, "START confirmed")

    retry(c, m, Operation.START, Outcome.ACCEPTED)


    print("\nN: Failed backend execution replay")

    c, r, m, clock = fixture()

    arm(m)

    send(m, Operation.START, Outcome.IN_PROGRESS)

    c.finish(
        "start",
        accepted=False,
        error="Injected execution failure",
    )

    results = m.collect()

    check(len(results) == 1, "One failed completion")

    expect(results[0], Outcome.FAILED, "Failure confirmed")

    check(not m.armed, "Failure revokes authorization")

    result = retry(
        c,
        m,
        Operation.START,
        Outcome.FAILED,
    )

    check(
        result.reason == "Injected execution failure",
        "Original failure reason preserved",
    )

    arm(m)

    retry(c, m, Operation.START, Outcome.DENIED)

    complete(c, m, Operation.START, "start")


    print("\nO: ARM and DISARM invalidation")

    c, r, m, clock = fixture()

    arm(m)

    send(m, Operation.DISARM, Outcome.ACCEPTED)

    check(not m.armed, "Authorization removed")

    retry(c, m, Operation.DISARM, Outcome.ACCEPTED)

    retry(c, m, Operation.ARM, Outcome.DENIED)

    arm(m)

    retry(c, m, Operation.DISARM, Outcome.DENIED)

    check(m.armed, "Old DISARM cannot revoke new authorization")


    print("\nP: SET_MODE invalidates previous command replay")

    c, r, m, clock = running()

    complete(c, m, Operation.PAUSE, "pause")

    complete(
        c,
        m,
        Operation.AUTO,
        "resume",
        requires_ack=False,
    )

    retry(c, m, Operation.PAUSE, Outcome.DENIED)

    complete(
        c,
        m,
        Operation.HOLD,
        "pause",
        requires_ack=False,
    )

    check(
        m.get_diagnostics()["replay_entries"] == 0,
        "No COMMAND_ACK cache for SET_MODE",
    )

    retry(c, m, Operation.RESUME, Outcome.DENIED)

    check(c.state == "PAUSED", "SET_MODE state preserved")


    print("\nQ: Priority ABORT and superseded START")

    c, r, m, clock = fixture()

    arm(m)

    send(m, Operation.START, Outcome.IN_PROGRESS)

    send(m, Operation.ABORT, Outcome.IN_PROGRESS)

    c.finish("start")

    results = m.collect()

    check(len(results) == 1, "START completion collected")

    expect(results[0], Outcome.ACCEPTED, "Actual START confirmed")

    check(m.pending_count == 1, "ABORT remains pending")

    retry(c, m, Operation.START, Outcome.DENIED)

    retry(c, m, Operation.ABORT, Outcome.IN_PROGRESS)

    c.finish("abort")

    results = m.collect()

    check(len(results) == 1, "ABORT completion collected")

    expect(results[0], Outcome.ACCEPTED, "ABORT confirmed")

    retry(c, m, Operation.ABORT, Outcome.ACCEPTED)

    retry(c, m, Operation.START, Outcome.DENIED)

    check(not m.armed, "Final authorization revoked")


    print("\nR: Shutdown invalidates replay")

    c, r, m, clock = running()

    m.request_shutdown()

    retry(c, m, Operation.START, Outcome.DENIED)

    retry(c, m, Operation.ARM, Outcome.DENIED)

    check(not m.armed, "Shutdown disarms")

    check(
        m.get_diagnostics()["replay_entries"] == 0,
        "Shutdown clears replay cache",
    )


    print("\nS: Correlation fault invalidates replay")

    c, r, m, clock = running()

    c.results.append({
        "command": "pause",
        "generation": c.generation,
        "accepted": True,
        "error": None,
    })

    check(m.collect() == [], "No fabricated completion")

    check(
        m.get_diagnostics()["fault"] is not None,
        "Correlation fault latched",
    )

    retry(c, m, Operation.START, Outcome.DENIED)

    check(not m.armed, "Fault revokes authorization")

    check(
        m.get_diagnostics()["replay_entries"] == 0,
        "Fault clears replay cache",
    )


    print("\nT: Replay configuration and capacity")

    invalid_settings = (
        {"replay_window": 0},
        {"replay_window": -1},
        {"replay_window": float("nan")},
        {"replay_window": float("inf")},
        {"replay_window": True},
        {"replay_window": "10"},
        {"maximum_replay_entries": 0},
        {"maximum_replay_entries": -1},
        {"maximum_replay_entries": True},
        {"maximum_replay_entries": 1.5},
    )

    for settings in invalid_settings:

        try:
            fixture(**settings)
        except ValueError:
            check(True, f"Invalid configuration rejected: {settings}")
        else:
            check(False, f"Invalid configuration accepted: {settings}")

    c, r, m, clock = fixture(
        maximum_replay_entries=1
    )

    arm(m)

    complete(c, m, Operation.START, "start")

    for _ in range(5):

        complete(c, m, Operation.PAUSE, "pause")

        check(
            m.get_diagnostics()["replay_entries"] <= 1,
            "Replay cache remains bounded",
        )

        complete(c, m, Operation.RESUME, "resume")

        check(
            m.get_diagnostics()["replay_entries"] <= 1,
            "Replay cache remains bounded",
        )

    diagnostics = m.get_diagnostics()

    check(
        diagnostics["maximum_replay_entries"] == 1,
        "Configured capacity preserved",
    )

    check(
        diagnostics["replay_invalidations"] > 0,
        "Superseded entries invalidated",
    )

    retry(c, m, Operation.RESUME, Outcome.ACCEPTED)

    print("\nFINAL REPLAY DIAGNOSTICS")
    print(m.get_diagnostics())

    print(
        "\nCOMMAND REPLAY CHECKS PASSED:",
        base.checks,
        "/",
        base.checks,
    )


if __name__ == "__main__":
    main()
