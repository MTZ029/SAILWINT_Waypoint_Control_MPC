
"""Simulation-only revision tracking for immutable wind snapshots."""

from dataclasses import dataclass
import math

from async_optimization_worker import WindSnapshot


@dataclass(frozen=True)
class ForecastRevision:
    revision: int
    snapshot: WindSnapshot
    observed_at: float


class ForecastRevisionTracker:

    def __init__(self):
        self._current = None
        self._last_observed_at = None

    @property
    def current(self):
        return self._current

    @staticmethod
    def validate(snapshot, time_s):

        if not isinstance(snapshot, WindSnapshot):
            raise TypeError("Expected WindSnapshot")

        if not math.isfinite(time_s) or time_s < 0:
            raise ValueError("Invalid observation time")

        if not math.isfinite(snapshot.speed) or snapshot.speed < 0:
            raise ValueError("Invalid wind speed")

        if (
            not math.isfinite(snapshot.direction)
            or not 0 <= snapshot.direction <= 360
        ):
            raise ValueError("Invalid wind direction")

        if (
            snapshot.center is not None
            and not math.isfinite(snapshot.center)
        ):
            raise ValueError("Invalid wind field centre")

    def update(self, snapshot, time_s):

        self.validate(snapshot, time_s)

        if (
            self._last_observed_at is not None
            and time_s < self._last_observed_at
        ):
            raise ValueError("Forecast observation time moved backwards")

        if self._current is None:

            self._current = ForecastRevision(
                revision=0,
                snapshot=snapshot,
                observed_at=time_s
            )

        elif snapshot != self._current.snapshot:

            self._current = ForecastRevision(
                revision=self._current.revision + 1,
                snapshot=snapshot,
                observed_at=time_s
            )

        self._last_observed_at = time_s

        return self._current

    def is_current(self, revision):

        return (
            self._current is not None
            and type(revision) is int
            and revision == self._current.revision
        )
