
"""Simulation-only adaptive prediction horizon estimation."""

from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class LatencyParameters:

    initial_horizon: float = 15.
    minimum_horizon: float = 3.
    maximum_horizon: float = 25.

    margin: float = 2.

    alpha_up: float = .8
    alpha_down: float = .3

    window_size: int = 3

    replanning_interval: float = 30.

    def __post_init__(self):

        values = (
            self.initial_horizon,
            self.minimum_horizon,
            self.maximum_horizon,
            self.margin,
            self.alpha_up,
            self.alpha_down,
            self.replanning_interval
        )

        if not all(map(math.isfinite, values)):
            raise ValueError("Nonfinite latency parameters")

        if not (
            0 < self.minimum_horizon
            <= self.initial_horizon
            <= self.maximum_horizon
            < self.replanning_interval
        ):
            raise ValueError("Invalid prediction horizon bounds")

        if self.margin < 0:
            raise ValueError("Invalid latency margin")

        if not 0 < self.alpha_down <= self.alpha_up <= 1:
            raise ValueError("Invalid smoothing coefficients")

        if (
            type(self.window_size) is not int
            or self.window_size < 1
        ):
            raise ValueError("Invalid latency window")


class AdaptiveLatencyEstimator:

    def __init__(self, parameters=LatencyParameters()):

        self.parameters = parameters

        self.reset()

    def reset(self):

        p = self.parameters

        self._estimate = max(
            0.,
            p.initial_horizon - p.margin
        )

        self._recent = deque(
            maxlen=p.window_size
        )

        self._horizon = p.initial_horizon

        self._observations = 0

        self._last_latency = None

    @property
    def horizon(self):

        return self._horizon

    @property
    def estimated_latency(self):

        return self._estimate

    @property
    def observations(self):

        return self._observations

    @property
    def recent_latencies(self):

        return tuple(self._recent)

    def observe(self, latency_seconds):

        if (
            isinstance(latency_seconds, bool)
            or not isinstance(latency_seconds, (int, float))
            or not math.isfinite(latency_seconds)
            or latency_seconds < 0
        ):
            raise ValueError("Invalid latency observation")

        latency = float(latency_seconds)

        p = self.parameters

        # Respond quickly to increasing workload,
        # but cautiously to decreasing workload.

        alpha = (
            p.alpha_up
            if latency > self._estimate
            else p.alpha_down
        )

        self._estimate = (
            alpha * latency
            + (1. - alpha) * self._estimate
        )

        # Retain recent computational peaks.

        self._recent.append(latency)

        recent_maximum = max(self._recent)

        required_horizon = (
            max(self._estimate, recent_maximum)
            + p.margin
        )

        # Bound the prediction horizon.

        self._horizon = min(
            p.maximum_horizon,
            max(
                p.minimum_horizon,
                required_horizon
            )
        )

        self._observations += 1
        self._last_latency = latency

        return self._horizon

    def get_summary(self):

        p = self.parameters

        recent_maximum = (
            max(self._recent)
            if self._recent
            else None
        )

        required_horizon = (
            max(self._estimate, recent_maximum)
            + p.margin
            if recent_maximum is not None
            else p.initial_horizon
        )

        return dict(
            observations=self._observations,
            last_latency_seconds=self._last_latency,
            estimated_latency_seconds=self._estimate,
            recent_maximum_seconds=recent_maximum,
            prediction_horizon_seconds=self._horizon,
            required_horizon_seconds=required_horizon,
            maximum_horizon_seconds=p.maximum_horizon,
            upper_bound_limited=(
                required_horizon > p.maximum_horizon
            )
        )
