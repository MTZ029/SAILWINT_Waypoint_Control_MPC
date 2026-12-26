
"""Simulation-only forecast-aware asynchronous MPC supervisor."""

import math

from async_planning_pipeline import make_request
from safe_route_switching import activate, Policy
from forecast_revision import ForecastRevisionTracker


class AsyncMPCSupervisor:

    def __init__(
        self,
        worker,
        deadline,
        interval=30.,
        latency=15.,
        policy=Policy(),
        **settings
    ):
        if (
            not all(map(math.isfinite, (deadline, interval, latency)))
            or not 0 < latency < interval
        ):
            raise ValueError('Invalid scheduling settings')

        self.worker = worker
        self.deadline = deadline
        self.interval = interval
        self.latency = latency

        self.policy = policy
        self.settings = dict(settings)

        self.state = 'IDLE'
        self.next_plan = -math.inf
        self.sequence = 0

        self.pending = None
        self.candidate = None
        self.events = []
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

    def tick(self, active, wind, mission_version):

        t = active.vessel.time

        # Handle mission identity changes.
        if self.version != mission_version:
            self.version = mission_version
            self.candidate = None
            self.next_plan = t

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

        # Always drain outstanding background work.
        if self.pending is not None:

            result = self.worker.poll()

            if result is not None:

                rid, version, activation, requested_revision = (
                    self.pending
                )

                self.pending = None

                identity_valid = (
                    version == mission_version
                    and result.get('request_id') == rid
                    and result.get('mission_version') == version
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

                if not identity_valid:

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

        # Never activate a route after mission termination.
        if (
            active.status != 'RUNNING'
            or t >= self.deadline - 1e-8
        ):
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

        # Submit a new forecast-aware planning request.
        if (
            t >= self.next_plan - 1e-8
            and t + self.latency < self.deadline
        ):

            self.sequence += 1
            self.next_plan = t + self.interval

            try:

                job = make_request(
                    self.sequence,
                    mission_version,
                    active,
                    current.snapshot,
                    self.latency,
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

                return self.state

            self.pending = (
                self.sequence,
                mission_version,
                t + self.latency,
                revision
            )

            self.state = 'PLANNING'

            self.record(
                t,
                'SUBMITTED',
                forecast_revision=revision
            )

        return self.state
