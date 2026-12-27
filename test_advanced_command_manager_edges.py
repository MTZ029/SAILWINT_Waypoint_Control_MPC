"""Additional controlled command manager boundary tests."""

from test_advanced_command_manager import (
    fixture,
    request,
    arm,
    check,
    expect,
    Operation,
    Outcome,
)

import test_advanced_command_manager as base


def main():

    print("\nA: Shutdown with pending START")

    c, r, m = fixture()

    arm(m)

    expect(
        m.handle(request(Operation.START)),
        Outcome.IN_PROGRESS,
        "START queued before shutdown",
    )

    m.request_shutdown()

    check(not m.armed, "Shutdown immediately disarms")
    check(m.pending_count == 1, "Outstanding request retained")

    expect(
        m.handle(request(Operation.START)),
        Outcome.DENIED,
        "Shutdown blocks retransmitted START",
    )

    c.finish(
        "start",
        accepted=False,
        error="Shutdown requested",
    )

    results = m.collect()

    check(len(results) == 1, "One shutdown completion")

    expect(
        results[0],
        Outcome.FAILED,
        "Cancelled START reports failure",
    )

    check(m.pending_count == 0, "Pending START released")
    check(not m.armed, "Manager remains disarmed")
    check(m.collect() == [], "No duplicate completion")


    print("\nB: START completes before priority ABORT")

    c, r, m = fixture()

    arm(m)

    expect(
        m.handle(request(Operation.START)),
        Outcome.IN_PROGRESS,
        "START queued",
    )

    expect(
        m.handle(request(Operation.ABORT)),
        Outcome.IN_PROGRESS,
        "Priority ABORT queued",
    )

    c.finish("start")

    results = m.collect()

    check(len(results) == 1, "START completion collected")

    expect(
        results[0],
        Outcome.ACCEPTED,
        "Actual successful START reported",
    )

    check(m.pending_count == 1, "ABORT remains pending")

    expect(
        m.handle(request(Operation.PAUSE)),
        Outcome.DENIED,
        "PAUSE blocked while ABORT pending",
    )

    c.finish("abort")

    results = m.collect()

    check(len(results) == 1, "ABORT completion collected")

    expect(
        results[0],
        Outcome.ACCEPTED,
        "ABORT confirmed",
    )

    check(c.state == "ABORTED", "Backend terminal state")
    check(not m.armed, "ABORT removes authorization")
    check(m.pending_count == 0, "All commands released")
    check(c.calls == ["start", "abort"], "Dispatch order preserved")


    print("\nC: Coordinator returns False")

    c, r, m = fixture()

    arm(m)

    c.start = lambda: False

    expect(
        m.handle(request(Operation.START)),
        Outcome.DENIED,
        "False queue response denied",
    )

    check(m.pending_count == 0, "No phantom pending command")
    check(m.submitted == 0, "No phantom submission")
    check(m.collect() == [], "No fabricated completion")


    print("\nD: Valid completion followed by correlation fault")

    c, r, m = fixture()

    arm(m)

    expect(
        m.handle(request(Operation.START)),
        Outcome.IN_PROGRESS,
        "START queued before mixed results",
    )

    c.finish("start")

    c.results.append({
        "command": "pause",
        "generation": c.generation,
        "accepted": True,
        "error": None,
    })

    results = m.collect()

    check(len(results) == 1, "No fabricated PAUSE completion")

    check(
        results[0].request.operation == Operation.START,
        "Original START identity preserved",
    )

    check(
        m.correlation_errors == 1,
        "Unmatched result counted",
    )

    check(
        m.get_diagnostics()["fault"] is not None,
        "Correlation fault latched",
    )

    check(not m.armed, "Correlation fault disarms")
    check(m.pending_count == 0, "No unresolved entries")

    expect(
        m.handle(request(Operation.ARM)),
        Outcome.DENIED,
        "Faulted manager cannot rearm",
    )

    print(
        "OBSERVATION | Mixed-cycle START outcome:",
        results[0].outcome.value,
    )

    print(
        "OBSERVATION | Backend state:",
        c.state,
    )

    print(
        "OBSERVATION | Manager fault:",
        m.get_diagnostics()["fault"],
    )


    print("\nE: Shutdown followed by successful START completion")

    c, r, m = fixture()

    arm(m)

    expect(
        m.handle(request(Operation.START)),
        Outcome.IN_PROGRESS,
        "START pending",
    )

    m.request_shutdown()

    c.finish("start")

    results = m.collect()

    check(len(results) == 1, "Outstanding result collected")
    check(not m.armed, "Shutdown authorization remains revoked")
    check(m.pending_count == 0, "Outstanding request released")

    print(
        "OBSERVATION | START outcome during shutdown:",
        results[0].outcome.value,
    )

    print(
        "OBSERVATION | Backend state during shutdown:",
        c.state,
    )

    print(
        "\nCOMMAND MANAGER EDGE CHECKS PASSED:",
        base.checks, "/", base.checks,
    )


if __name__ == "__main__":
    main()
