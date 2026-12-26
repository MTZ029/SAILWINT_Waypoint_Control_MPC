
"""Simulation-only background prediction, optimization and validation."""

from dataclasses import dataclass
from copy import deepcopy
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from time import perf_counter
import math
import os

from future_state_predictor import predicted_request
from async_optimization_worker import solve_request, WindSnapshot
from safe_route_switching import prepare, Policy


@dataclass(frozen=True)
class PipelineRequest:
    request_id: int
    mission_version: int
    active: object
    wind: WindSnapshot
    latency: float
    deadline: float
    settings: dict
    policy: Policy = Policy()
    forecast_revision: int = 0


def make_request(
    request_id,
    mission_version,
    active,
    wind,
    latency,
    deadline,
    policy=Policy(),
    *,
    forecast_revision=0,
    **settings
):
    if (
        not math.isfinite(latency)
        or latency < 0
        or not math.isfinite(deadline)
        or deadline <= active.vessel.time
    ):
        raise ValueError('Invalid timing')

    if (
        type(forecast_revision) is not int
        or forecast_revision < 0
    ):
        raise ValueError('Invalid forecast revision')

    return PipelineRequest(
        request_id=request_id,
        mission_version=mission_version,
        active=deepcopy(active),
        wind=deepcopy(wind),
        latency=latency,
        deadline=deadline,
        settings=deepcopy(settings),
        policy=policy,
        forecast_revision=forecast_revision
    )


def run_pipeline(job):
    start = perf_counter()

    out = dict(
        request_id=job.request_id,
        mission_version=job.mission_version,
        forecast_revision=job.forecast_revision,
        pid=os.getpid(),
        source_time=job.active.vessel.time
    )

    def finish(status, **fields):
        return dict(
            out,
            status=status,
            pipeline_seconds=perf_counter() - start,
            **fields
        )

    # Stage 1: Future state prediction.
    predicted, req = predicted_request(
        job.request_id,
        job.active,
        job.wind,
        job.latency,
        job.deadline,
        **job.settings
    )

    out['prediction_seconds'] = perf_counter() - start

    if req is None:
        return finish(
            'NO_REQUEST',
            reason=predicted.status
        )

    out['activation_time'] = req.time_s

    # Stage 2: Route optimization.
    tick = perf_counter()

    result = solve_request(req)

    out['optimization_seconds'] = perf_counter() - tick

    if result['status'] != 'FEASIBLE':
        return finish(
            result['status'],
            reason='No feasible plan'
        )

    # Stage 3: Nonlinear route validation.
    tick = perf_counter()

    decision = prepare(
        predicted,
        predicted,
        req,
        result,
        job.wind,
        job.mission_version,
        job.mission_version,
        job.policy
    )

    out['validation_seconds'] = perf_counter() - tick

    return finish(
        'READY' if decision['status'] == 'ACCEPT' else 'REJECT',
        predicted=predicted,
        request=req,
        decision=decision,
        reason=decision['reason']
    )


class PlanningPipeline:

    def __init__(self):
        self._pool = ProcessPoolExecutor(
            max_workers=1,
            mp_context=get_context('spawn')
        )

        self._future = None
        self._closed = False

    def submit(self, job):
        if self._closed or self._future is not None:
            raise RuntimeError('Pipeline closed or busy')

        self._job = deepcopy(job)
        self._start = perf_counter()

        self._future = self._pool.submit(
            run_pipeline,
            self._job
        )

    def poll(self):
        if self._future is None or not self._future.done():
            return None

        try:
            result = self._future.result()

        except Exception as exc:
            result = dict(
                request_id=self._job.request_id,
                mission_version=self._job.mission_version,
                forecast_revision=self._job.forecast_revision,
                status='ERROR',
                reason=repr(exc)
            )

        result['latency_seconds'] = (
            perf_counter() - self._start
        )

        self._future = None
        self._job = None

        return result

    def close(self):
        self._closed = True

        self._pool.shutdown(
            wait=True,
            cancel_futures=True
        )

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
