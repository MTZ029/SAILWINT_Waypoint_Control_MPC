
"""Deterministic tests for forecast-aware asynchronous route activation."""

from dataclasses import replace

from async_optimization_worker import WindSnapshot
from safe_route_switching import signature

from test_async_mpc_supervisor import setup, advance


def check(name, condition):
    assert condition, name
    print(name + ": PASSED")


def rejected(supervisor, request_id, reason):
    return any(
        e['status'] == 'REJECTED'
        and e['request_id'] == request_id
        and reason in e['reason']
        for e in supervisor.events
    )


def main():

    # Test 1: Initial forecast identity.
    a, w, p, s = setup()

    check(
        "Initial request forecast revision",
        p.job.forecast_revision == 0
        and s.pending[3] == 0
    )

    # Test 2: Equivalent forecasts do not trigger replanning.
    equivalent = WindSnapshot(
        w.speed, w.direction, w.center
    )

    s.tick(a, equivalent, 1)

    check(
        "Equivalent forecast preserves pending request",
        p.count == 1
        and s.forecast_tracker.current.revision == 0
    )

    # Test 3: Unchanged forecast permits activation.
    p.finish()
    due = p.result['activation_time']

    s.tick(a, w, 1)
    advance(a, w, due)
    s.tick(a, w, 1)

    check(
        "Current forecast candidate accepted",
        s.events[-1]['status'] == 'ACCEPTED'
    )

    # Test 4: Forecast changes while optimization is pending.
    a, w, p, s = setup()

    new_wind = replace(w, speed=w.speed + 1.)

    advance(a, w, 1.)
    before = signature(a)

    s.tick(a, new_wind, 1)

    check(
        "Forecast revision increments during planning",
        s.forecast_tracker.current.revision == 1
    )

    check(
        "No overlapping requests after forecast change",
        p.count == 1
        and s.pending[3] == 0
    )

    p.finish()
    s.tick(a, new_wind, 1)

    check(
        "Outdated background result rejected",
        rejected(s, 1, 'Stale or invalid forecast revision')
    )

    check(
        "Active route preserved after stale result",
        signature(a) == before
    )

    check(
        "Immediate replanning with current forecast",
        p.count == 2
        and p.job.forecast_revision == 1
        and p.job.wind == new_wind
    )

    # Test 5: Forecast changes while candidate awaits activation.
    a, w, p, s = setup()

    p.finish()
    s.tick(a, w, 1)

    check(
        "Candidate waiting for activation",
        s.candidate is not None
    )

    advance(a, w, 1.)
    before = signature(a)

    s.tick(a, new_wind, 1)

    check(
        "Waiting candidate invalidated",
        s.candidate is None
        and rejected(s, 1, 'Forecast changed before activation')
    )

    check(
        "Waiting candidate rejection preserves active route",
        signature(a) == before
    )

    check(
        "Replacement request uses new revision",
        p.count == 2
        and p.job.forecast_revision == 1
    )

    # Test 6: A -> B -> A does not revive old requests.
    a, w, p, s = setup()

    advance(a, w, 1.)
    s.tick(a, new_wind, 1)

    advance(a, w, 2.)
    s.tick(a, w, 1)

    check(
        "Returning forecast receives a new revision",
        s.forecast_tracker.current.revision == 2
    )

    p.finish()
    s.tick(a, w, 1)

    check(
        "Original revision remains stale",
        rejected(s, 1, 'Stale or invalid forecast revision')
        and p.job.forecast_revision == 2
    )

    # Test 7: Incorrect result metadata.
    a, w, p, s = setup()

    p.finish()
    p.result['forecast_revision'] = 99

    before = signature(a)
    s.tick(a, w, 1)

    check(
        "Incorrect forecast identity rejected",
        rejected(s, 1, 'Stale or invalid forecast revision')
        and signature(a) == before
    )

    # Test 8: Missing result metadata.
    a, w, p, s = setup()

    p.finish()
    del p.result['forecast_revision']

    s.tick(a, w, 1)

    check(
        "Missing forecast identity rejected",
        rejected(s, 1, 'Stale or invalid forecast revision')
    )

    # Test 9: Environmental change at activation time.
    a, w, p, s = setup()

    p.finish()
    due = p.result['activation_time']

    s.tick(a, w, 1)
    advance(a, w, due)

    before = signature(a)
    s.tick(a, new_wind, 1)

    check(
        "Forecast change at activation prevents switching",
        rejected(s, 1, 'Forecast changed before activation')
        and signature(a) == before
    )

    # Test 10: Terminal mission prevents replanning.
    a, w, p, s = setup()

    p.finish()
    a.status = 'SUCCESS'

    s.tick(a, new_wind, 1)

    check(
        "Terminal mission prevents new planning",
        s.state == 'TERMINAL'
        and p.count == 1
        and s.candidate is None
    )

    print("ALL FORECAST-AWARE SUPERVISOR TESTS PASSED")


if __name__ == "__main__":
    main()
