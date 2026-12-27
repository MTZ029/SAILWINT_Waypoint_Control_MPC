import multiprocessing as mp

from time import monotonic, sleep
from advanced_qgc_adapter import AdvancedQGCAdapter


checks = []


def check(condition, description):
    if not condition:
        raise AssertionError(description)

    checks.append(description)
    print("PASS |", description)


def rejects(action):
    try:
        action()
    except RuntimeError:
        return True
    return False


class ControlledOptimizer:

    def __init__(self, outcomes):
        self.outcomes = list(outcomes)
        self.calls = []

    def close(self, timeout=None):
        self.calls.append(timeout)

        outcome = (
            self.outcomes.pop(0)
            if self.outcomes else True
        )

        if isinstance(outcome, Exception):
            raise outcome

        return outcome


class ControlledNavigation:

    def __init__(self, outcomes,
                 status="ABORTED", delay=0.):

        self.outcomes = list(outcomes)
        self.status = status
        self.delay = delay
        self.calls = []

    def get_state(self):
        return {
            "status": self.status,
            "simulation_only": True
        }

    def get_diagnostics(self):
        return {}

    def close(self, timeout):
        self.calls.append(timeout)

        sleep(min(self.delay, timeout))

        outcome = (
            self.outcomes.pop(0)
            if self.outcomes else True
        )

        if outcome is True:
            self.status = "CLOSED"

        return outcome


def make_adapter(optimizer, worker=None):
    adapter = AdvancedQGCAdapter()

    adapter._optimizer = optimizer
    adapter._worker = worker
    adapter._status = "ABORTED"

    return adapter


def main():

    initial_children = {
        child.pid
        for child in mp.active_children()
    }

    print("\nEXPERIMENT A: Confirmed optimizer shutdown")

    optimizer = ControlledOptimizer([True])
    adapter = make_adapter(optimizer)

    check(
        adapter.close(timeout=.25) is True,
        "Confirmed optimizer shutdown succeeds"
    )

    check(
        len(optimizer.calls) == 1,
        "Optimizer shutdown called exactly once"
    )

    check(
        0 <= optimizer.calls[0] <= .25,
        "Optimizer receives bounded budget"
    )

    check(
        adapter._optimizer is None,
        "Confirmed optimizer ownership released"
    )

    check(
        adapter.get_state()["status"] == "CLOSED",
        "CLOSED published"
    )

    check(
        adapter.close(timeout=0.) is True,
        "Repeated close idempotent"
    )

    print("\nEXPERIMENT B: Incomplete optimizer shutdown")

    optimizer = ControlledOptimizer([False, True])
    adapter = make_adapter(optimizer)

    started = monotonic()

    check(
        adapter.close(timeout=.25) is False,
        "Incomplete shutdown explicitly reported"
    )

    print("CLOSE ATTEMPT TIME:", monotonic() - started)

    check(
        adapter.get_state()["status"] == "CLOSING",
        "CLOSING published"
    )

    check(
        adapter._optimizer is optimizer,
        "Unfinished optimizer ownership retained"
    )

    check(
        not adapter._closed,
        "No false CLOSED flag"
    )

    check(
        "incomplete" in adapter.get_state()["reason"],
        "Incomplete shutdown reason preserved"
    )

    check(
        rejects(lambda: adapter.prepare(None)),
        "Preparation blocked during shutdown"
    )

    check(
        rejects(adapter.start),
        "START blocked during shutdown"
    )

    check(
        rejects(adapter.abort),
        "ABORT blocked during shutdown"
    )

    check(
        rejects(adapter.retire),
        "Retirement blocked during shutdown"
    )

    check(
        adapter.close(timeout=.25) is True,
        "Explicit shutdown retry succeeds"
    )

    check(
        len(optimizer.calls) == 2,
        "Same optimizer receives shutdown retry"
    )

    check(
        adapter._optimizer is None,
        "Optimizer released after confirmation"
    )

    check(
        adapter.get_state()["status"] == "CLOSED",
        "CLOSED after confirmed cleanup"
    )

    print("\nEXPERIMENT C: Optimizer shutdown exception")

    optimizer = ControlledOptimizer([
        RuntimeError("Injected cleanup failure"),
        True
    ])

    adapter = make_adapter(optimizer)

    check(
        adapter.close(timeout=.25) is False,
        "Cleanup exception reported as incomplete"
    )

    check(
        adapter._optimizer is optimizer,
        "Optimizer retained after exception"
    )

    check(
        "Injected cleanup failure"
        in adapter.get_state()["reason"],
        "Original exception preserved"
    )

    check(
        adapter.get_state()["status"] == "CLOSING",
        "Exception does not produce false CLOSED"
    )

    check(
        adapter.close(timeout=.25) is True,
        "Shutdown retry after exception succeeds"
    )

    check(
        adapter._optimizer is None,
        "Optimizer released after successful retry"
    )

    print("\nEXPERIMENT D: Incomplete retirement")

    optimizer = ControlledOptimizer([False, True])
    worker = ControlledNavigation([True])

    adapter = make_adapter(optimizer, worker)

    check(
        adapter.retire(timeout=.25) is False,
        "Incomplete retirement explicitly reported"
    )

    check(
        adapter.get_state()["status"] == "RETIRING",
        "RETIRING published"
    )

    check(
        adapter._worker is None,
        "Stopped navigation worker released"
    )

    check(
        adapter._optimizer is optimizer,
        "Unfinished optimizer retained"
    )

    check(
        rejects(lambda: adapter.prepare(None)),
        "New preparation blocked during retirement"
    )

    check(
        rejects(adapter.start),
        "START blocked during retirement"
    )

    check(
        rejects(adapter.pause),
        "PAUSE blocked during retirement"
    )

    check(
        rejects(adapter.resume),
        "RESUME blocked during retirement"
    )

    check(
        rejects(adapter.abort),
        "ABORT blocked during retirement"
    )

    check(
        adapter.poll()["status"] == "RETIRING",
        "Polling cannot restore previous mission"
    )

    check(
        adapter.retire(timeout=.25) is True,
        "Explicit retirement retry succeeds"
    )

    check(
        adapter.get_state()["status"] == "IDLE",
        "IDLE restored after cleanup"
    )

    check(
        adapter._optimizer is None,
        "Retired optimizer ownership released"
    )

    check(
        not adapter._retiring,
        "Retirement lifecycle cleared"
    )

    check(
        len(worker.calls) == 1,
        "Navigation cleanup not repeated"
    )

    check(
        adapter.close() is True,
        "Retired adapter closes"
    )

    print("\nEXPERIMENT E: Navigation cleanup ordering")

    optimizer = ControlledOptimizer([True])
    worker = ControlledNavigation([False, True])

    adapter = make_adapter(optimizer, worker)

    check(
        adapter.close(timeout=.25) is False,
        "Incomplete navigation shutdown reported"
    )

    check(
        adapter._worker is worker,
        "Unfinished navigation ownership retained"
    )

    check(
        adapter._optimizer is optimizer,
        "Optimizer ownership retained"
    )

    check(
        not optimizer.calls,
        "Optimizer not closed before navigation stops"
    )

    check(
        adapter.close(timeout=.25) is True,
        "Ordered shutdown retry succeeds"
    )

    check(
        len(optimizer.calls) == 1,
        "Optimizer closed after navigation stops"
    )

    check(
        adapter._worker is None
        and adapter._optimizer is None,
        "Both resource owners released"
    )

    print("\nEXPERIMENT F: Shared retirement budget")

    optimizer = ControlledOptimizer([True])

    worker = ControlledNavigation(
        [True],
        delay=.10
    )

    adapter = make_adapter(optimizer, worker)

    check(
        adapter.retire(timeout=.25) is True,
        "Shared-budget retirement succeeds"
    )

    print("NAVIGATION BUDGET:", worker.calls[0])
    print("OPTIMIZER BUDGET:", optimizer.calls[0])

    check(
        0 <= worker.calls[0] <= .25,
        "Navigation receives original remaining budget"
    )

    check(
        0 <= optimizer.calls[0] <= .16,
        "Optimizer receives reduced remaining budget"
    )

    check(
        optimizer.calls[0] < worker.calls[0],
        "Budget not restarted for optimizer"
    )

    check(
        adapter.close() is True,
        "Shared-budget adapter closes"
    )

    print("\nEXPERIMENT G: Shutdown supersedes retirement")

    optimizer = ControlledOptimizer([False, True])
    adapter = make_adapter(optimizer)

    check(
        adapter.retire(timeout=.25) is False,
        "Retirement remains incomplete"
    )

    check(
        adapter.close(timeout=.25) is True,
        "Permanent shutdown supersedes retirement"
    )

    check(
        adapter.get_state()["status"] == "CLOSED",
        "Superseding shutdown confirms CLOSED"
    )

    check(
        not adapter._retiring,
        "Retirement lifecycle cleared by shutdown"
    )

    check(
        adapter._optimizer is None,
        "Superseding shutdown releases optimizer"
    )

    print("\nEXPERIMENT H: Active mission retirement protection")

    optimizer = ControlledOptimizer([True])

    worker = ControlledNavigation(
        [True],
        status="RUNNING"
    )

    adapter = make_adapter(optimizer, worker)

    check(
        rejects(adapter.retire),
        "Active mission cannot be retired"
    )

    check(
        not adapter._retiring,
        "Rejected retirement does not change lifecycle"
    )

    check(
        not optimizer.calls and not worker.calls,
        "Rejected retirement does not release resources"
    )

    check(
        adapter.get_state()["status"] == "RUNNING",
        "Active mission state preserved"
    )

    check(
        adapter.close() is True,
        "Permanent shutdown remains available"
    )

    print("\nEXPERIMENT I: Invalid shutdown budgets")

    adapter = AdvancedQGCAdapter()

    for method in (adapter.close, adapter.retire):

        for value in (
            -1.,
            float("nan"),
            float("inf"),
            True,
            "invalid"
        ):

            rejected = False

            try:
                method(timeout=value)
            except (ValueError, TypeError):
                rejected = True

            check(
                rejected,
                f"{method.__name__} rejects {value!r}"
            )

    check(
        adapter.get_state()["status"] == "IDLE",
        "Invalid budgets do not change lifecycle"
    )

    check(
        adapter.close() is True,
        "Adapter closes after invalid budget tests"
    )

    print("\nEXPERIMENT J: Unconfirmed optimizer result")

    optimizer = ControlledOptimizer([None, True])
    adapter = make_adapter(optimizer)

    check(
        adapter.close(timeout=.25) is False,
        "None is not accepted as confirmed cleanup"
    )

    check(
        adapter._optimizer is optimizer,
        "Unconfirmed cleanup retains ownership"
    )

    check(
        adapter.close(timeout=.25) is True,
        "Confirmed retry succeeds"
    )

    print("\nEXPERIMENT K: Final resource verification")

    final_children = {
        child.pid
        for child in mp.active_children()
    }

    check(
        not final_children - initial_children,
        "No additional multiprocessing children"
    )

    assert len(checks) == 79, len(checks)

    print(
        "\nADAPTER OPTIMIZER CHECKS PASSED:",
        f"{len(checks)}/79"
    )


if __name__ == "__main__":
    mp.freeze_support()
    main()
