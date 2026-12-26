
from dataclasses import replace, FrozenInstanceError

from async_optimization_worker import WindSnapshot
from forecast_revision import ForecastRevisionTracker


def check(name, condition):
    assert condition, name
    print(name + ": PASSED")


def expect_error(name, function, error_type=ValueError):
    try:
        function()
    except error_type:
        print(name + ": PASSED")
    else:
        raise AssertionError(name)


def main():

    tracker = ForecastRevisionTracker()

    west = WindSnapshot(5., 270., -30.)
    east = WindSnapshot(5., 270., 30.)

    check("Uninitialized tracker",
          tracker.current is None and not tracker.is_current(0))

    r0 = tracker.update(west, 0.)

    check("Initial forecast revision",
          r0.revision == 0 and tracker.is_current(0))

    r = tracker.update(west, 30.)

    check("Unchanged forecast",
          r == r0 and r.revision == 0)

    r = tracker.update(
        WindSnapshot(5., 270., -30.), 120.
    )

    check("Equivalent independent snapshot",
          r.revision == 0)

    r1 = tracker.update(east, 150.)

    check("Spatial wind shift",
          r1.revision == 1 and r1.snapshot == east)

    check("Old revision invalidated",
          not tracker.is_current(0))

    check("New revision current",
          tracker.is_current(1))

    check("Repeated updated forecast",
          tracker.update(east, 180.).revision == 1)

    r2 = tracker.update(west, 210.)

    check("Return to previous forecast",
          r2.revision == 2 and r2.snapshot == west)

    check("Original revision remains stale",
          not tracker.is_current(0))

    r3 = tracker.update(
        replace(west, speed=6.), 240.
    )

    check("Wind speed revision",
          r3.revision == 3)

    r4 = tracker.update(
        replace(r3.snapshot, direction=90.), 270.
    )

    check("Wind direction revision",
          r4.revision == 4)

    check("Observation timestamp",
          r4.observed_at == 270.)

    expect_error(
        "Negative wind speed rejected",
        lambda: tracker.update(
            WindSnapshot(-1., 270.), 300.
        )
    )

    expect_error(
        "Nonfinite wind speed rejected",
        lambda: tracker.update(
            WindSnapshot(float("nan"), 270.), 300.
        )
    )

    expect_error(
        "Invalid wind direction rejected",
        lambda: tracker.update(
            WindSnapshot(5., 361.), 300.
        )
    )

    expect_error(
        "Nonfinite wind centre rejected",
        lambda: tracker.update(
            WindSnapshot(5., 270., float("inf")), 300.
        )
    )

    expect_error(
        "Invalid observation time rejected",
        lambda: tracker.update(west, float("nan"))
    )

    expect_error(
        "Backwards observation time rejected",
        lambda: tracker.update(west, 200.)
    )

    expect_error(
        "Invalid snapshot type rejected",
        lambda: tracker.update({}, 300.),
        TypeError
    )

    expect_error(
        "Immutable forecast revision",
        lambda: setattr(r4, "revision", 99),
        FrozenInstanceError
    )

    check("Invalid updates preserve valid revision",
          tracker.current == r4)

    check("Historical snapshot preserved",
          r0.snapshot == west and r0.revision == 0)

    print("ALL FORECAST REVISION TESTS PASSED")


if __name__ == "__main__":
    main()
