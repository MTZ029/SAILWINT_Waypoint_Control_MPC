"""Deterministic command manager validation; simulation only."""

from collections import deque

from advanced_command_protocol import (
    DecodedCommand,
    Decision,
    Operation,
)

from advanced_command_manager import (
    AdvancedCommandManager,
    Outcome,
)


checks = 0


def check(condition, description):

    global checks

    if not condition:
        raise AssertionError(description)

    checks += 1
    print("PASS |", description)


class Receiver:

    def __init__(self):
        self.receiving = False


class Coordinator:

    def __init__(self):

        self.generation = 1
        self.backend_generation = 1
        self.upload = object()

        self.status = "READY"
        self.state = "READY"

        self.calls = []
        self.pending = {}
        self.results = deque()

        self.reject = False

    @property
    def ready(self):

        return (
            self.status == "READY"
            and self.state == "READY"
            and self.upload is not None
            and self.backend_generation == self.generation
            and not self.pending
            and not self.results
        )

    def get_state(self):

        return {
            "status": self.state,
            "simulation_only": True,
        }

    def _queue(self, name):

        if self.reject:
            raise RuntimeError("Injected coordinator rejection")

        self.calls.append(name)
        self.pending[name] = self.generation

        return True

    def start(self):
        return self._queue("start")

    def pause(self):
        return self._queue("pause")

    def resume(self):
        return self._queue("resume")

    def abort(self):
        return self._queue("abort")

    def collect_command_result(self):

        return (
            self.results.popleft()
            if self.results else None
        )

    def finish(
        self,
        name,
        accepted=True,
        error=None,
        generation=None,
    ):

        original = self.pending.pop(name)

        if generation is None:
            generation = original

        if accepted:

            self.state = {
                "start": "RUNNING",
                "pause": "PAUSED",
                "resume": "RUNNING",
                "abort": "ABORTED",
            }[name]

            self.status = self.state

        self.results.append({
            "command": name,
            "generation": generation,
            "accepted": accepted,
            "error": error,
        })


OWNER = (255, 190)
FOREIGN = (254, 191)


COMMANDS = {
    Operation.ARM: 400,
    Operation.DISARM: 400,
    Operation.START: 300,
    Operation.PAUSE: 193,
    Operation.RESUME: 193,
    Operation.HOLD: 176,
    Operation.AUTO: 176,
    Operation.ABORT: 185,
}


def request(
    operation,
    source=OWNER,
    confirmation=0,
    requires_ack=True,
):

    return DecodedCommand(
        decision=Decision.VALID,
        operation=operation,
        source=source,
        command=COMMANDS[operation] if requires_ack else None,
        confirmation=confirmation,
        requires_ack=requires_ack,
    )


def fixture():

    c = Coordinator()
    r = Receiver()
    m = AdvancedCommandManager(c, r)

    return c, r, m


def expect(result, outcome, description):

    check(result is not None, description + " returned result")
    check(result.outcome == outcome, description)


def arm(m):

    expect(
        m.handle(request(Operation.ARM)),
        Outcome.ACCEPTED,
        "ARM accepted",
    )

    check(m.armed, "Authorization established")


def running():

    c, r, m = fixture()

    arm(m)

    expect(
        m.handle(request(Operation.START)),
        Outcome.IN_PROGRESS,
        "START queued",
    )

    c.finish("start")

    results = m.collect()

    check(len(results) == 1, "One START completion")
    expect(results[0], Outcome.ACCEPTED, "START confirmed")

    return c, r, m


def main():

    print("\nA: ARM and DISARM eligibility")

    c, r, m = fixture()

    check(not m.armed, "Initially disarmed")
    check(m.pending_count == 0, "Initially no pending commands")

    c.status = c.state = "PREPARING"

    expect(
        m.handle(request(Operation.ARM)),
        Outcome.DENIED,
        "ARM denied during preparation",
    )

    c.status = c.state = "READY"
    r.receiving = True

    expect(
        m.handle(request(Operation.ARM)),
        Outcome.DENIED,
        "ARM denied during upload",
    )

    r.receiving = False

    arm(m)

    check(c.calls == [], "ARM does not invoke backend")

    expect(
        m.handle(request(Operation.ARM)),
        Outcome.ACCEPTED,
        "Repeated ARM is idempotent",
    )

    expect(
        m.handle(request(Operation.ARM, FOREIGN)),
        Outcome.DENIED,
        "Foreign ARM denied",
    )

    expect(
        m.handle(request(Operation.DISARM, FOREIGN)),
        Outcome.DENIED,
        "Foreign DISARM denied",
    )

    expect(
        m.handle(request(Operation.DISARM)),
        Outcome.ACCEPTED,
        "DISARM accepted",
    )

    check(not m.armed, "Authorization removed")
    check(c.calls == [], "DISARM does not invoke backend")


    print("\nB: Unauthorized execution")

    c, r, m = fixture()

    for op in (
        Operation.START,
        Operation.PAUSE,
        Operation.RESUME,
        Operation.HOLD,
        Operation.AUTO,
    ):

        expect(
            m.handle(request(op)),
            Outcome.DENIED,
            op.value + " denied without ARM",
        )

    check(c.calls == [], "Unauthorized commands not dispatched")


    print("\nC: Asynchronous START")

    arm(m)

    original = request(Operation.START)

    result = m.handle(original)

    expect(result, Outcome.IN_PROGRESS, "START queued")
    check(result.request is original, "Original request preserved")
    check(result.generation == 1, "Generation preserved")
    check(m.pending_count == 1, "START pending")
    check(c.calls == ["start"], "One backend START")
    check(m.collect() == [], "No premature final result")

    c.finish("start")

    results = m.collect()

    check(len(results) == 1, "Exactly one final result")
    expect(results[0], Outcome.ACCEPTED, "START confirmed")
    check(results[0].request is original, "Final request correlated")
    check(results[0].generation == 1, "Final generation correlated")
    check(m.pending_count == 0, "Pending START released")
    check(m.armed, "Authorization retained while running")
    check(m.collect() == [], "Completion consumed only once")

    expect(
        m.handle(request(Operation.DISARM)),
        Outcome.DENIED,
        "Active DISARM denied",
    )

    expect(
        m.handle(request(Operation.START)),
        Outcome.DENIED,
        "Repeated START while running denied",
    )

    check(c.calls == ["start"], "No duplicate backend START")


    print("\nD: PAUSE and HOLD")

    expect(
        m.handle(request(Operation.PAUSE)),
        Outcome.IN_PROGRESS,
        "PAUSE queued",
    )

    check(m.collect() == [], "PAUSE not prematurely accepted")

    c.finish("pause")

    results = m.collect()

    check(len(results) == 1, "One PAUSE completion")
    expect(results[0], Outcome.ACCEPTED, "PAUSE confirmed")
    check(m.armed, "Authorization retained while paused")

    expect(
        m.handle(request(Operation.HOLD)),
        Outcome.DENIED,
        "HOLD denied when already paused",
    )


    print("\nE: RESUME and AUTO")

    expect(
        m.handle(request(Operation.RESUME)),
        Outcome.IN_PROGRESS,
        "RESUME queued",
    )

    c.finish("resume")

    expect(
        m.collect()[0],
        Outcome.ACCEPTED,
        "RESUME confirmed",
    )

    hold = request(Operation.HOLD, requires_ack=False)

    expect(
        m.handle(hold),
        Outcome.IN_PROGRESS,
        "SET_MODE HOLD queued",
    )

    c.finish("pause")

    result = m.collect()[0]

    expect(result, Outcome.ACCEPTED, "HOLD confirmed")
    check(not result.request.requires_ack, "SET_MODE metadata retained")

    auto = request(Operation.AUTO, requires_ack=False)

    expect(
        m.handle(auto),
        Outcome.IN_PROGRESS,
        "SET_MODE AUTO queued",
    )

    c.finish("resume")

    result = m.collect()[0]

    expect(result, Outcome.ACCEPTED, "AUTO confirmed")
    check(not result.request.requires_ack, "AUTO requires no COMMAND_ACK")

    c2, r2, m2 = fixture()

    arm(m2)

    expect(
        m2.handle(request(Operation.AUTO)),
        Outcome.DENIED,
        "AUTO cannot implicitly START",
    )

    check(c2.calls == [], "AUTO did not start ready mission")


    print("\nF: Priority ABORT correlation")

    c, r, m = fixture()

    arm(m)

    expect(
        m.handle(request(Operation.START)),
        Outcome.IN_PROGRESS,
        "START pending before ABORT",
    )

    expect(
        m.handle(request(Operation.ABORT)),
        Outcome.IN_PROGRESS,
        "Priority ABORT queued",
    )

    check(m.pending_count == 2, "Both requests tracked")
    check(c.calls == ["start", "abort"], "ABORT not blocked by START")

    c.finish(
        "start",
        accepted=False,
        error="Superseded by ABORT",
    )

    c.finish("abort")

    results = m.collect()

    check(len(results) == 2, "Both completions collected")
    expect(results[0], Outcome.FAILED, "Superseded START failed")
    expect(results[1], Outcome.ACCEPTED, "ABORT confirmed")
    check(results[0].request.operation == Operation.START, "START correlation")
    check(results[1].request.operation == Operation.ABORT, "ABORT correlation")
    check(not m.armed, "ABORT revokes authorization")
    check(m.pending_count == 0, "Both pending entries released")

    c, r, m = fixture()

    c.status = c.state = "PREPARING"

    expect(
        m.handle(request(Operation.ABORT)),
        Outcome.IN_PROGRESS,
        "Unarmed preparation cancellation allowed",
    )

    c.finish("abort")

    expect(
        m.collect()[0],
        Outcome.ACCEPTED,
        "Preparation cancellation confirmed",
    )


    print("\nG: Pending retransmissions")

    c, r, m = fixture()

    arm(m)

    expect(
        m.handle(request(Operation.START)),
        Outcome.IN_PROGRESS,
        "Original START queued",
    )

    for confirmation in (0, 1, 2):

        expect(
            m.handle(
                request(
                    Operation.START,
                    confirmation=confirmation,
                )
            ),
            Outcome.IN_PROGRESS,
            "Pending START retransmission recognized",
        )

    check(c.calls == ["start"], "Retransmissions not reexecuted")
    check(m.pending_count == 1, "One pending transaction")
    check(m.get_diagnostics()["duplicates"] == 3, "Duplicate counter correct")

    expect(
        m.handle(request(Operation.START, FOREIGN)),
        Outcome.DENIED,
        "Foreign pending START denied",
    )

    c.finish("start")

    check(len(m.collect()) == 1, "Only one original final completion")


    print("\nH: Foreign sender protection")

    c, r, m = running()

    for op in (
        Operation.PAUSE,
        Operation.HOLD,
        Operation.ABORT,
    ):

        expect(
            m.handle(request(op, FOREIGN)),
            Outcome.DENIED,
            "Foreign " + op.value + " denied",
        )

    check(c.calls == ["start"], "Foreign commands not dispatched")
    check(m.armed, "Owner authorization preserved")


    print("\nI: Mission identity and upload protection")

    c, r, m = fixture()

    arm(m)

    r.receiving = True

    expect(
        m.handle(request(Operation.START)),
        Outcome.DENIED,
        "START blocked during upload",
    )

    r.receiving = False

    c.generation += 1
    c.backend_generation = c.generation

    check(not m.armed, "Replacement invalidates authorization")

    expect(
        m.handle(request(Operation.START)),
        Outcome.DENIED,
        "New generation requires fresh ARM",
    )

    arm(m)

    c.backend_generation = None

    check(not m.armed, "Backend generation mismatch disarms")

    c.backend_generation = c.generation

    arm(m)

    c.upload = None
    c.status = c.state = "IDLE"

    check(not m.armed, "Mission clearing disarms")
    check(c.calls == [], "No unintended execution")


    print("\nJ: Backend rejection and failure")

    c, r, m = fixture()

    arm(m)

    c.reject = True

    expect(
        m.handle(request(Operation.START)),
        Outcome.DENIED,
        "Coordinator rejection propagated",
    )

    check(m.pending_count == 0, "Rejected command not retained")
    check(m.submitted == 0, "Rejected command not counted as queued")

    c.reject = False

    expect(
        m.handle(request(Operation.START)),
        Outcome.IN_PROGRESS,
        "START queued after rejection",
    )

    c.finish(
        "start",
        accepted=False,
        error="Injected execution failure",
    )

    result = m.collect()[0]

    expect(result, Outcome.FAILED, "Backend failure propagated")
    check(result.reason == "Injected execution failure", "Failure reason retained")
    check(not m.armed, "Execution failure disarms")
    check(m.pending_count == 0, "Failed command released")


    print("\nK: Stale and unmatched results")

    c, r, m = fixture()

    arm(m)

    expect(
        m.handle(request(Operation.START)),
        Outcome.IN_PROGRESS,
        "START queued before stale result",
    )

    c.generation += 1

    c.finish("start")

    result = m.collect()[0]

    expect(result, Outcome.FAILED, "Old-generation result rejected")
    check(result.generation == 1, "Original generation retained")
    check(not m.armed, "Stale result disarms")

    c, r, m = fixture()

    arm(m)

    expect(
        m.handle(request(Operation.START)),
        Outcome.IN_PROGRESS,
        "START queued before mismatched result",
    )

    c.finish("start", generation=99)

    results = m.collect()

    check(len(results) == 1, "Pending request resolved after mismatch")
    expect(results[0], Outcome.FAILED, "Mismatched result fails closed")
    check(m.pending_count == 0, "Pending entries cleared")
    check(not m.armed, "Correlation fault disarms")
    check(m.correlation_errors == 1, "Correlation error counted")
    check(m.get_diagnostics()["fault"] is not None, "Fault latched")

    expect(
        m.handle(request(Operation.ARM)),
        Outcome.DENIED,
        "Faulted manager cannot rearm",
    )

    c, r, m = fixture()

    c.results.append({
        "command": "pause",
        "generation": 1,
        "accepted": True,
        "error": None,
    })

    check(m.collect() == [], "Unsolicited result not attributed")
    check(m.correlation_errors == 1, "Unsolicited result counted")
    check(m.get_diagnostics()["fault"] is not None, "Unsolicited result latches fault")


    print("\nL: Shutdown and terminal cleanup")

    c, r, m = fixture()

    arm(m)

    m.request_shutdown()

    check(not m.armed, "Shutdown revokes authorization")

    expect(
        m.handle(request(Operation.ARM)),
        Outcome.DENIED,
        "Shutdown blocks ARM",
    )

    expect(
        m.handle(request(Operation.START)),
        Outcome.DENIED,
        "Shutdown blocks START",
    )

    check(c.calls == [], "Shutdown prevents new dispatch")
    check(m.get_diagnostics()["closing"], "Closing state exposed")

    for status in ("SUCCESS", "FAILED", "ABORTED", "ERROR", "CLOSED"):

        c, r, m = fixture()

        arm(m)

        c.status = c.state = status

        check(not m.armed, status + " invalidates authorization")


    print("\nM: Decoder decision propagation")

    c, r, m = fixture()

    ignored = DecodedCommand(Decision.IGNORED)

    check(m.handle(ignored) is None, "Ignored request produces no result")

    for decision, outcome in (
        (Decision.DENIED, Outcome.DENIED),
        (Decision.UNSUPPORTED, Outcome.UNSUPPORTED),
    ):

        decoded = DecodedCommand(
            decision=decision,
            source=OWNER,
            command=999,
            requires_ack=True,
            reason="Injected decoder decision",
        )

        result = m.handle(decoded)

        expect(result, outcome, "Decoder " + decision.value)
        check(result.reason == decoded.reason, "Decoder reason retained")
        check(result.request is decoded, "Decoder request preserved")

    check(c.calls == [], "Rejected decoder requests never execute")

    try:
        m.handle(None)
    except TypeError:
        check(True, "Invalid request type rejected")
    else:
        raise AssertionError("Invalid request type accepted")


    print("\nN: Diagnostic consistency")

    c, r, m = running()

    diagnostics = m.get_diagnostics()

    check(diagnostics["simulation_only"], "Simulation-only flag")
    check(diagnostics["submitted"] == 1, "Submission counter")
    check(diagnostics["completed"] == 1, "Completion counter")
    check(diagnostics["pending_count"] == 0, "Pending counter")
    check(diagnostics["armed_generation"] == 1, "Armed generation")
    check(diagnostics["armed_source"] == OWNER, "Armed source")
    check(diagnostics["correlation_errors"] == 0, "No correlation errors")
    check(diagnostics["fault"] is None, "No fault")

    print("\nFINAL DIAGNOSTICS:", diagnostics)

    print(
        "\nADVANCED COMMAND MANAGER CHECKS PASSED:",
        checks, "/", checks,
    )


if __name__ == "__main__":
    main()
