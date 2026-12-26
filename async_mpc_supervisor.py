"""Simulation-only forecast-aware asynchronous MPC supervisor."""

import math

from sampling_grid import align_horizon
from async_planning_pipeline import make_request
from safe_route_switching import activate, Policy
from forecast_revision import ForecastRevisionTracker
from adaptive_latency import (
    LatencyParameters,
    AdaptiveLatencyEstimator
)


class AsyncMPCSupervisor:

    def __init__(
        self,
        worker,
        deadline,
        interval=30.,
        latency=15.,
        policy=Policy(),
        *,
        adaptive_latency=False,
        latency_parameters=None,
        **settings
    ):
        if (
            not all(map(math.isfinite, (deadline, interval, latency)))
            or not 0 < latency < interval
        ):
            raise ValueError('Invalid scheduling settings')

        self.worker = worker

        self.recovery_aware = callable(
            getattr(worker, 'can_submit', None)
        )

        self.last_worker_state = None

        self.deadline = deadline
        self.interval = interval
        self.latency = latency

        if type(adaptive_latency) is not bool:
            raise ValueError('Invalid adaptive latency mode')

        self.adaptive_latency = adaptive_latency
        self.latency_estimator = None
        self.latency_history = []

        if self.adaptive_latency:

            if latency_parameters is None:

                latency_parameters = LatencyParameters(
                    initial_horizon=latency,
                    replanning_interval=interval
                )

            if not isinstance(
                latency_parameters,
                LatencyParameters
            ):
                raise TypeError('Invalid latency parameters')

            if not math.isclose(
                latency_parameters.replanning_interval,
                interval,
                rel_tol=0.,
                abs_tol=1e-10
            ):
                raise ValueError('Latency interval mismatch')

            if not math.isclose(
                latency_parameters.initial_horizon,
                latency,
                rel_tol=0.,
                abs_tol=1e-10
            ):
                raise ValueError('Initial horizon mismatch')

            self.latency_estimator = AdaptiveLatencyEstimator(
                latency_parameters
            )

        self.policy = policy
        self.settings = dict(settings)

        self.state = 'IDLE'
        self.next_plan = -math.inf
        self.sequence = 0

        self.pending = None
        self.candidate = None
        self.events = []
        self.energy_history = []
        self._energy_rows = {}
        self.version = None

        # Environmental identity.
        self.forecast_tracker = ForecastRevisionTracker()

    def record(
        self,
        t,
        status,
        reason='',
        request_id=None,
        forecast_revision=None
    ):
        current = self.forecast_tracker.current

        if request_id in self._energy_rows and status in ('READY', 'ACCEPTED', 'REJECTED'):
            row = self._energy_rows[request_id]
            row['activation_status'] = status
            row['activated'] = status == 'ACCEPTED'
            row['activation_reason'] = reason
            row['decision_time_s'] = t
        self.events.append(dict(
            time_s=t,
            status=status,
            reason=reason,
            request_id=(
                self.sequence
                if request_id is None
                else request_id
            ),
            forecast_revision=forecast_revision,
            current_forecast_revision=(
                None if current is None else current.revision
            )
        ))

    @property
    def prediction_horizon(self):

        if self.latency_estimator is None:
            return self.latency

        return self.latency_estimator.horizon

    def observe_planning_latency(
        self,
        t,
        result,
        request_id,
        requested_version,
        requested_revision,
        used_horizon,
        identity_valid
    ):

        if self.latency_estimator is None:
            return

        status = result.get('status')
        measured = result.get('latency_seconds')

        previous = self.prediction_horizon

        included = False
        reason = ''

        if not identity_valid:
            reason = 'Invalid mission or request identity'

        elif (
            type(result.get('forecast_revision')) is not int
            or result.get('forecast_revision')
            != requested_revision
        ):
            reason = 'Invalid forecast identity'

        elif status not in (
            'READY',
            'REJECT',
            'INFEASIBLE'
        ):
            reason = 'Incomplete or unsuccessful computation'

        elif (
            isinstance(measured, bool)
            or not isinstance(measured, (int, float))
            or not math.isfinite(measured)
            or measured < 0
        ):
            reason = 'Invalid latency measurement'

        else:

            self.latency_estimator.observe(measured)
            included = True
            reason = 'Completed planning computation'

        self.latency_history.append(dict(
            time_s=t,
            request_id=request_id,
            mission_version=requested_version,
            forecast_revision=requested_revision,
            worker_status=status,
            used_horizon_s=used_horizon,
            measured_latency_s=measured,
            previous_horizon_s=previous,
            next_horizon_s=self.prediction_horizon,
            included=included,
            reason=reason,
            upper_bound_limited=(
                self.latency_estimator.get_summary()[
                    'upper_bound_limited'
                ]
            )
        ))

    def observe_worker_state(self, t):

        if not self.recovery_aware:
            return None

        state = self.worker.state

        if state != self.last_worker_state:

            previous = self.last_worker_state

            self.last_worker_state = state

            self.record(
                t,
                'WORKER_STATE',
                f'{previous} -> {state}'
            )

            if (
                state == 'IDLE'
                and previous in (
                    'RECOVERING',
                    'COOLDOWN'
                )
            ):

                self.next_plan = t

                self.record(
                    t,
                    'WORKER_RECOVERED',
                    'Fresh replanning enabled'
                )

            elif state in ('EXHAUSTED', 'CLOSED'):

                self.record(
                    t,
                    'DEGRADED',
                    f'Planning worker {state}'
                )

        return state


    def tick(self, active, wind, mission_version):

        t = active.vessel.time

        # Handle mission identity changes.
        if self.version != mission_version:
            if self.candidate is not None:
                self.record(t, 'REJECTED', 'Mission changed before activation',
                            request_id=self.candidate['request_id'],
                            forecast_revision=self.candidate['forecast_revision'])
            self.version = mission_version
            self.candidate = None
            self.next_plan = t

            if self.latency_estimator is not None:
                self.latency_estimator.reset()

        # Observe the current immutable forecast.
        previous = self.forecast_tracker.current

        current = self.forecast_tracker.update(wind, t)

        revision = current.revision

        forecast_changed = (
            previous is not None
            and previous.revision != revision
        )

        if forecast_changed:

            self.record(
                t,
                'FORECAST_CHANGED',
                f'Revision {previous.revision} -> {revision}',
                forecast_revision=revision
            )

            # Request replanning as soon as the worker is available.
            self.next_plan = t

            # Invalidate a candidate waiting for activation.
            if self.candidate is not None:

                stale = self.candidate

                self.record(
                    t,
                    'REJECTED',
                    'Forecast changed before activation',
                    request_id=stale['request_id'],
                    forecast_revision=stale['forecast_revision']
                )

                self.candidate = None

        # Recovery must progress even when the failed
        # request has already been removed.

        if (
            self.recovery_aware
            and self.pending is None
        ):

            unexpected = self.worker.poll()

            if unexpected is not None:

                self.record(
                    t,
                    'REJECTED',
                    'Result without outstanding request',
                    request_id=unexpected.get(
                        'request_id'
                    ),
                    forecast_revision=unexpected.get(
                        'forecast_revision'
                    )
                )

        self.observe_worker_state(t)

        # Always drain outstanding background work.
        if self.pending is not None:

            result = self.worker.poll()

            if result is not None:

                (
                    rid,
                    version,
                    activation,
                    requested_revision,
                    used_horizon
                ) = self.pending

                self.pending = None

                identity_valid = (
                    version == mission_version
                    and result.get('request_id') == rid
                    and result.get('mission_version') == version
                )

                self.observe_planning_latency(
                    t,
                    result,
                    rid,
                    version,
                    requested_revision,
                    used_horizon,
                    identity_valid
                )

                revision_valid = (
                    type(result.get('forecast_revision')) is int
                    and result.get('forecast_revision')
                    == requested_revision
                    and self.forecast_tracker.is_current(
                        requested_revision
                    )
                )

                timing_valid = (
                    isinstance(
                        result.get('activation_time'),
                        (int, float)
                    )
                    and math.isclose(
                        result['activation_time'],
                        activation,
                        rel_tol=0,
                        abs_tol=1e-8
                    )
                )

                comparison = result.get('energy_comparison')
                if isinstance(comparison, dict):
                    inc = result.get('incumbent_evaluation') or {}
                    cand = result.get('candidate_evaluation') or {}
                    row = dict(comparison)
                    row.update(request_id=rid, mission_version=version,
                               forecast_revision=requested_revision, time_s=t,
                               activation_time=activation, worker_status=result.get('status'),
                               identity_valid=identity_valid, revision_valid=revision_valid,
                               timing_valid=timing_valid,
                               incumbent_final_energy_wh=inc.get('final_energy_wh'),
                               candidate_final_energy_wh=cand.get('final_energy_wh'),
                               incumbent_evaluation_seconds=inc.get('evaluation_seconds'),
                               candidate_evaluation_seconds=cand.get('evaluation_seconds'),
                               activated=False, activation_status='NOT_ACTIVATED',
                               activation_reason='', decision_time_s=t)
                    self.energy_history.append(row)
                    self._energy_rows[rid] = row
                    if identity_valid and revision_valid and timing_valid and comparison.get('mission_risk'):
                        self.record(t, 'MISSION_RISK', comparison.get('reason', ''),
                                    request_id=rid, forecast_revision=requested_revision)

                worker_failure = (
                    self.recovery_aware
                    and result.get('status') in (
                        'TIMEOUT',
                        'ERROR'
                    )
                )

                if worker_failure:

                    self.record(
                        t,
                        'WORKER_TIMEOUT'
                        if result.get('status') == 'TIMEOUT'
                        else 'WORKER_ERROR',
                        result.get('reason')
                        or 'Background worker failure',
                        request_id=rid,
                        forecast_revision=requested_revision
                    )

                    # Preserve the active navigation route.
                    # Never activate the failed result.

                    self.candidate = None
                    self.next_plan = t

                elif not identity_valid:

                    self.record(
                        t,
                        'REJECTED',
                        'Mission or request identity mismatch',
                        request_id=rid,
                        forecast_revision=requested_revision
                    )

                elif not revision_valid:

                    self.record(
                        t,
                        'REJECTED',
                        'Stale or invalid forecast revision',
                        request_id=rid,
                        forecast_revision=requested_revision
                    )

                    self.next_plan = t

                elif (
                    result.get('status') == 'READY'
                    and timing_valid
                ):

                    self.candidate = result

                    self.record(
                        t,
                        'READY',
                        request_id=rid,
                        forecast_revision=requested_revision
                    )

                else:

                    self.record(
                        t,
                        'REJECTED',
                        result.get('reason')
                        or 'Invalid or unsuccessful result',
                        request_id=rid,
                        forecast_revision=requested_revision
                    )

        worker_state = self.observe_worker_state(t)

        # Never activate a route after mission termination.
        if (
            active.status != 'RUNNING'
            or t >= self.deadline - 1e-8
        ):
            if self.candidate is not None:
                self.record(t, 'REJECTED', 'Mission terminated before activation',
                            request_id=self.candidate['request_id'],
                            forecast_revision=self.candidate['forecast_revision'])
            self.candidate = None
            self.state = 'TERMINAL'
            return self.state

        # Candidate waiting for scheduled activation.
        if self.candidate is not None:

            r = self.candidate
            due = r['activation_time']

            # Recheck forecast immediately before activation.
            if not self.forecast_tracker.is_current(
                r['forecast_revision']
            ):

                self.record(
                    t,
                    'REJECTED',
                    'Forecast revision invalid at activation',
                    request_id=r['request_id'],
                    forecast_revision=r['forecast_revision']
                )

                self.candidate = None
                self.next_plan = t

            elif t < due - 1e-8:

                self.state = 'WAIT_ACTIVATION'
                return self.state

            else:

                self.candidate = None
                accepted = False

                if t - due <= self.policy.max_late_s:

                    accepted = activate(
                        active,
                        r['decision'],
                        mission_version,
                        r['request_id']
                    )

                self.record(
                    t,
                    'ACCEPTED' if accepted else 'REJECTED',
                    '' if accepted
                    else 'Expired or state signature mismatch',
                    request_id=r['request_id'],
                    forecast_revision=r['forecast_revision']
                )

                self.state = 'IDLE'
                return self.state

        # Do not submit overlapping background requests.
        if self.pending is not None:

            self.state = 'PLANNING'
            return self.state

        self.state = 'IDLE'

        if self.recovery_aware:

            if worker_state in ('EXHAUSTED', 'CLOSED'):

                self.state = 'DEGRADED'

                return self.state

            if not self.worker.can_submit():

                self.state = (
                    'RECOVERING'
                    if worker_state == 'RECOVERING'
                    else 'COOLDOWN'
                    if worker_state == 'COOLDOWN'
                    else 'WORKER_UNAVAILABLE'
                )

                return self.state

        # Select the horizon for this request only.
        raw_horizon = self.prediction_horizon
        selected_horizon = align_horizon(raw_horizon)
        if selected_horizon >= self.interval:
            return self.state

        # Submit a new forecast-aware planning request.
        if (
            t >= self.next_plan - 1e-8
            and t + selected_horizon < self.deadline
        ):

            self.sequence += 1
            self.next_plan = t + self.interval

            try:

                job = make_request(
                    self.sequence,
                    mission_version,
                    active,
                    current.snapshot,
                    selected_horizon,
                    self.deadline,
                    self.policy,
                    forecast_revision=revision,
                    **self.settings
                )

                self.worker.submit(job)

            except Exception as exc:

                self.record(
                    t,
                    'ERROR',
                    repr(exc),
                    forecast_revision=revision
                )

                if self.recovery_aware:

                    worker_state = (
                        self.observe_worker_state(t)
                    )

                    if worker_state in (
                        'RECOVERING',
                        'COOLDOWN',
                        'EXHAUSTED',
                        'CLOSED'
                    ):

                        self.next_plan = t

                        self.state = (
                            'DEGRADED'
                            if worker_state in (
                                'EXHAUSTED',
                                'CLOSED'
                            )
                            else worker_state
                        )

                return self.state

            self.pending = (
                self.sequence,
                mission_version,
                t + selected_horizon,
                revision,
                selected_horizon
            )

            self.state = 'PLANNING'

            self.record(
                t,
                'SUBMITTED',
                forecast_revision=revision
            )

        return self.state
