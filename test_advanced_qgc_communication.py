"""Controlled communication service validation."""

from collections import deque
from advanced_qgc_communication import AdvancedCommunication


checks = []


def check(name, condition):
    checks.append(bool(condition))
    print(
        ("PASS" if condition else "FAIL") + " | " + name,
        flush=True,
    )


class Connection:

    def __init__(self):
        self.messages = deque()
        self.closed = False
        self.close_calls = 0
        self.receive_calls = 0
        self.interrupt = False
        self.flood = False

    def recv_match(self, blocking=False):
        assert blocking is False

        self.receive_calls += 1

        if self.interrupt:
            self.interrupt = False
            raise ConnectionResetError("Injected interruption")

        if self.flood:
            return "MISSION"

        return self.messages.popleft() if self.messages else None

    def close(self):
        self.closed = True
        self.close_calls += 1


class Receiver:

    def __init__(self):
        self.receiving = False
        self.messages = []
        self.ticks = 0
        self.expire = False

    def handle_message(self, message):
        self.messages.append(message)
        return message == "MISSION"

    def tick(self):
        self.ticks += 1

        if self.expire:
            self.expire = False
            self.receiving = False
            return True

        return False


class Coordinator:

    def __init__(self):
        self.ready = True
        self.status = "READY"
        self.ticks = 0
        self.start_calls = 0
        self.close_calls = 0
        self.closing = False
        self.allow_close = False
        self.fail_close = False

    def tick(self):
        self.ticks += 1

        if self.closing:
            if self.fail_close:
                self.status = "ERROR"
            elif self.allow_close:
                self.status = "CLOSED"
            else:
                self.status = "CLOSING"

        return self.status

    def start(self):
        self.start_calls += 1
        return True

    def close(self):
        self.close_calls += 1
        self.closing = True


def build():
    connection = Connection()
    receiver = Receiver()
    coordinator = Coordinator()

    communication = AdvancedCommunication(
        connection,
        receiver,
        coordinator,
        maximum_messages=4,
    )

    return connection, receiver, coordinator, communication


def main():

    c, r, k, service = build()

    print("\nEXPERIMENT A: Normal communication")

    check("Construction performs no receive", c.receive_calls == 0)
    check("Construction performs no coordinator tick", k.ticks == 0)
    check("Initially ready", service.ready)

    c.messages.extend(["MISSION", "HEARTBEAT", "MISSION"])

    service.step()

    d = service.get_diagnostics()

    check("All three messages received", d["messages_received"] == 3)
    check("Two mission messages handled", d["messages_handled"] == 2)
    check("Unhandled message counted", d["messages_unhandled"] == 1)
    check("Coordinator advanced", k.ticks == 1)
    check("Receiver timer serviced", r.ticks == 1)
    check("Iteration counted", d["iterations"] == 1)

    print("\nEXPERIMENT B: Continuous message flood")

    c.flood = True

    before = c.receive_calls
    ticks = k.ticks

    for _ in range(10):
        service.step()

    d = service.get_diagnostics()

    check("Message processing bounded", c.receive_calls - before == 40)
    check("Coordinator progresses during flood", k.ticks - ticks == 10)
    check("Budget exhaustions recorded", d["budget_exhaustions"] == 10)
    check("All flood messages handled", d["messages_handled"] == 42)

    c.flood = False

    print("\nEXPERIMENT C: START protection")

    r.receiving = True

    check("Incomplete upload blocks readiness", not service.ready)

    try:
        service.start()
        blocked = False
    except RuntimeError:
        blocked = True

    check("START rejected during upload", blocked)
    check("No backend START issued", k.start_calls == 0)

    r.receiving = False
    k.ready = False

    check("Backend not ready blocks START", not service.ready)

    try:
        service.start()
        blocked = False
    except RuntimeError:
        blocked = True

    check("Unprepared START rejected", blocked)

    k.ready = True

    check("Valid START queued", service.start() is True)
    check("Exactly one backend START", k.start_calls == 1)

    print("\nEXPERIMENT D: Temporary connection interruption")

    c.interrupt = True
    ticks = k.ticks

    service.step()

    check(
        "Interruption recorded",
        service.get_diagnostics()["connection_interruptions"] == 1,
    )

    check("Coordinator still progresses", k.ticks == ticks + 1)
    check("Connection remains open", not c.closed)

    c.messages.append("MISSION")
    service.step()

    check("Communication resumes", not c.messages)

    print("\nEXPERIMENT E: Upload timeout without incoming messages")

    r.receiving = True
    r.expire = True

    service.step()

    check("Timeout timer serviced", not r.receiving)
    check(
        "Timeout counted",
        service.get_diagnostics()["upload_timeouts"] == 1,
    )

    check("Readiness restored", service.ready)

    print("\nEXPERIMENT F: Confirmed shutdown")

    service.request_shutdown()

    check("Shutdown blocks readiness", not service.ready)

    c.messages.append("MISSION")
    before = c.receive_calls

    service.step()

    check("Shutdown stops message reception", c.receive_calls == before)
    check("Socket retained during backend shutdown", not c.closed)
    check("Incomplete shutdown not reported closed", not service.closed)

    k.allow_close = True

    service.step()

    check("Backend confirmed CLOSED", k.status == "CLOSED")
    check("Connection released", c.closed)
    check("Communication confirmed CLOSED", service.closed)
    check("Socket closed exactly once", c.close_calls == 1)

    service.step()

    check("Repeated step does not close again", c.close_calls == 1)
    check("Repeated shutdown idempotent", service.shutdown(0) is True)

    print("\nEXPERIMENT G: Incomplete shutdown and retry")

    c, r, k, service = build()

    check("Zero-budget shutdown reports incomplete", service.shutdown(0) is False)
    check("Incomplete shutdown retains socket", not c.closed)
    check("Shutdown remains latched", service.closing)

    k.allow_close = True

    check("Explicit retry completes shutdown", service.shutdown(1) is True)
    check("Retry releases socket", c.closed)

    print("\nEXPERIMENT H: Backend shutdown error")

    c, r, k, service = build()

    k.fail_close = True

    check("Backend shutdown failure reported", service.shutdown(1) is False)
    check("Failure does not claim CLOSED", not service.closed)
    check("Failure retains socket ownership", not c.closed)

    k.fail_close = False
    k.allow_close = True

    check("Recovery retry succeeds", service.shutdown(1) is True)

    print("\nEXPERIMENT I: Invalid timing and message budgets")

    for value in (0, -1, True, 1.5):

        try:
            AdvancedCommunication(
                Connection(),
                Receiver(),
                Coordinator(),
                maximum_messages=value,
            )
            rejected = False

        except ValueError:
            rejected = True

        check(f"Invalid message budget rejected: {value!r}", rejected)

    c, r, k, service = build()

    for value in (-1, float("nan"), float("inf"), True):

        try:
            service.shutdown(value)
            rejected = False

        except ValueError:
            rejected = True

        check(f"Invalid shutdown timeout rejected: {value!r}", rejected)

    check("Invalid timing does not initiate shutdown", not service.closing)
    check("Invalid timing preserves connection", not c.closed)

    print(
        f"\nCOMMUNICATION CHECKS PASSED: "
        f"{sum(checks)} / {len(checks)}",
        flush=True,
    )

    return 0 if all(checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())
