
"""Deterministic recovery-aware MPC supervisor tests."""

from dataclasses import replace

from async_mpc_supervisor import AsyncMPCSupervisor

from async_planning_pipeline import run_pipeline

from safe_route_switching import signature

from numerical_state_equivalence import (
    equivalent_signatures
)

from test_async_mpc_supervisor import (
    setup,
    advance
)


def check(name, condition):

    assert condition, name

    print(name + ": PASSED", flush=True)


class RecoveryWorker:

    def __init__(self):

        self.state = "IDLE"

        self.job = None

        self.result = None

        self.count = 0

        self.poll_count = 0

        self.recovery_polls = 0

        self.generation = 0

        self.fail_submission = False


    def can_submit(self):

        return self.state == "IDLE"


    def submit(self, job):

        assert self.can_submit()

        self.count += 1

        if self.fail_submission:

            self.state = "RECOVERING"

            self.fail_submission = False

            raise RuntimeError(
                "Injected submission failure"
            )

        self.job = job

        self.state = "RUNNING"


    def poll(self):

        self.poll_count += 1

        if self.result is not None:

            result = self.result

            self.result = None

            self.job = None

            if result["status"] in (
                "TIMEOUT",
                "ERROR"
            ):

                self.state = "RECOVERING"

            else:

                self.state = "IDLE"

            return result

        if self.state == "RECOVERING":

            self.recovery_polls += 1

        return None


    def fail(self, status="TIMEOUT"):

        assert self.job is not None

        self.result = dict(
            request_id=self.job.request_id,
            mission_version=self.job.mission_version,
            forecast_revision=self.job.forecast_revision,
            status=status,
            reason="Injected " + status,
            latency_seconds=40.,
            worker_generation=self.generation,
            recovery_started=True
        )


    def finish(self):

        assert self.job is not None

        self.result = run_pipeline(self.job)

        assert self.result["status"] == "READY"

        self.result["latency_seconds"] = 1.

        self.result["worker_generation"] = (
            self.generation
        )


    def finish_recovery(self):

        self.generation += 1

        self.state = "COOLDOWN"


    def finish_cooldown(self):

        self.state = "IDLE"


def make_case():

    active, wind, _, old = setup()

    worker = RecoveryWorker()

    supervisor = AsyncMPCSupervisor(
        worker,
        deadline=old.deadline,
        interval=old.interval,
        latency=old.latency,
        policy=old.policy,
        adaptive_latency=True,
        **old.settings
    )

    return active, wind, worker, supervisor


def main():

    # -------------------------------------------------
    # Timeout and continued recovery polling.
    # -------------------------------------------------

    a, w, p, s = make_case()

    check(
        "Recovery interface detected",
        s.recovery_aware
    )

    check(
        "Initial planning request submitted",
        s.tick(a, w, 1) == "PLANNING"
        and p.count == 1
    )

    before = signature(a)

    horizon = s.prediction_horizon

    p.fail()

    state = s.tick(a, w, 1)

    check(
        "Timeout clears outstanding request",
        s.pending is None
        and s.candidate is None
    )

    check(
        "Timeout preserves active route",
        equivalent_signatures(
            before,
            signature(a)
        )
    )

    check(
        "Timeout excluded from adaptive learning",
        s.latency_estimator.observations == 0
        and s.prediction_horizon == horizon
        and not s.latency_history[-1]["included"]
    )

    check(
        "Timeout recorded explicitly",
        any(
            e["status"] == "WORKER_TIMEOUT"
            for e in s.events
        )
    )

    check(
        "Supervisor enters recovery state",
        state == "RECOVERING"
    )

    previous_polls = p.recovery_polls

    advance(a, w, 1.)

    s.tick(a, w, 1)

    check(
        "Recovery polled without pending request",
        p.recovery_polls > previous_polls
    )

    check(
        "No submission during recovery",
        p.count == 1
    )

    check(
        "Navigation advances during recovery",
        a.vessel.time > 0.
        and a.status == "RUNNING"
    )

    # -------------------------------------------------
    # Forecast and mission change during recovery.
    # -------------------------------------------------

    new_wind = replace(
        w,
        speed=w.speed + 1.
    )

    s.tick(a, new_wind, 2)

    check(
        "Forecast revision updated during recovery",
        s.forecast_tracker.current.revision == 1
    )

    check(
        "Mission version updated during recovery",
        s.version == 2
        and p.count == 1
    )

    p.finish_recovery()

    check(
        "Cooldown prevents submission",
        s.tick(a, new_wind, 2) == "COOLDOWN"
        and p.count == 1
    )

    p.finish_cooldown()

    check(
        "Immediate replanning after recovery",
        s.tick(a, new_wind, 2) == "PLANNING"
        and p.count == 2
    )

    check(
        "Replacement uses fresh request identity",
        p.job.request_id == 2
    )

    check(
        "Replacement uses latest mission",
        p.job.mission_version == 2
    )

    check(
        "Replacement uses latest forecast",
        p.job.forecast_revision == 1
        and p.job.wind == new_wind
    )

    check(
        "Replacement uses current vessel state",
        equivalent_signatures(
            signature(p.job.active),
            signature(a)
        )
    )

    check(
        "Recovery completion recorded",
        any(
            e["status"] == "WORKER_RECOVERED"
            for e in s.events
        )
    )

    # -------------------------------------------------
    # Genuine optimization after recovery.
    # -------------------------------------------------

    p.finish()

    due = p.result["activation_time"]

    check(
        "Recovered computation becomes candidate",
        s.tick(a, new_wind, 2)
        == "WAIT_ACTIVATION"
    )

    check(
        "Successful computation contributes latency",
        s.latency_estimator.observations == 1
    )

    advance(a, new_wind, due)

    s.tick(a, new_wind, 2)

    check(
        "Recovered route successfully activated",
        s.events[-1]["status"] == "ACCEPTED"
    )

    # -------------------------------------------------
    # Worker exception and recovery exhaustion.
    # -------------------------------------------------

    a, w, p, s = make_case()

    s.tick(a, w, 1)

    before = signature(a)

    p.fail("ERROR")

    s.tick(a, w, 1)

    check(
        "Worker exception recorded",
        any(
            e["status"] == "WORKER_ERROR"
            for e in s.events
        )
    )

    check(
        "Worker exception preserves navigation",
        equivalent_signatures(
            before,
            signature(a)
        )
    )

    check(
        "Worker exception excluded from learning",
        s.latency_estimator.observations == 0
    )

    p.state = "EXHAUSTED"

    check(
        "Recovery exhaustion enters degraded mode",
        s.tick(a, w, 1) == "DEGRADED"
    )

    count = p.count

    for _ in range(5):

        s.tick(a, w, 1)

    check(
        "Exhausted worker receives no requests",
        p.count == count
    )

    check(
        "Degraded transition recorded once",
        sum(
            e["status"] == "DEGRADED"
            for e in s.events
        ) == 1
    )

    advance(a, w, 1.)

    check(
        "Navigation continues in degraded mode",
        a.status == "RUNNING"
        and a.vessel.time > 0.
    )

    # -------------------------------------------------
    # Submission failure before pending assignment.
    # -------------------------------------------------

    a, w, p, s = make_case()

    p.fail_submission = True

    check(
        "Submission failure enters recovery",
        s.tick(a, w, 1) == "RECOVERING"
        and s.pending is None
    )

    p.finish_recovery()

    s.tick(a, w, 1)

    p.finish_cooldown()

    check(
        "Submission failure permits fresh retry",
        s.tick(a, w, 1) == "PLANNING"
        and p.count == 2
    )

    # -------------------------------------------------
    # Unsolicited result must never become candidate.
    # -------------------------------------------------

    a, w, p, s = make_case()

    p.result = dict(
        request_id=999,
        mission_version=1,
        forecast_revision=0,
        status="READY"
    )

    s.tick(a, w, 1)

    check(
        "Unsolicited result rejected",
        s.candidate is None
        and any(
            e["status"] == "REJECTED"
            and e["request_id"] == 999
            for e in s.events
        )
    )

    # -------------------------------------------------
    # Terminal mission must not restart optimization.
    # -------------------------------------------------

    a, w, p, s = make_case()

    s.tick(a, w, 1)

    p.fail()

    s.tick(a, w, 1)

    a.status = "SUCCESS"

    p.finish_recovery()

    p.finish_cooldown()

    check(
        "Terminal mission cannot restart planning",
        s.tick(a, w, 1) == "TERMINAL"
        and p.count == 1
        and s.candidate is None
    )

    # -------------------------------------------------
    # Closed worker must prohibit planning.
    # -------------------------------------------------

    a, w, p, s = make_case()

    p.state = "CLOSED"

    check(
        "Closed worker enters degraded mode",
        s.tick(a, w, 1) == "DEGRADED"
        and p.count == 0
    )

    print(
        "\nALL RECOVERY SUPERVISOR TESTS PASSED"
    )


if __name__ == "__main__":

    main()
