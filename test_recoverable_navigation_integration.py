
"""Validate recoverable navigation integration."""

from pathlib import Path

from async_spatial_regression import (
    output_root,
    create_pipeline
)

from async_planning_pipeline import (
    PlanningPipeline
)

from recoverable_planning_pipeline import (
    RecoverablePlanningPipeline
)

from worker_timeout_policy import (
    WorkerTimeoutParameters
)

from continuous_async_navigation_v2 import (
    execute_navigation
)

from test_async_mpc_supervisor import setup

from test_recovery_supervisor import (
    RecoveryWorker
)


def check(name, condition):

    assert condition, name

    print(
        name + ": PASSED",
        flush=True
    )


class DiagnosticWorker(RecoveryWorker):

    def __init__(self):

        super().__init__()

        self.events = []

    def submit(self, job):

        super().submit(job)

        self.events.append(dict(
            status="SUBMITTED",
            request_id=job.request_id,
            generation=self.generation
        ))

    def get_summary(self):

        return dict(
            state=self.state,
            generation=self.generation,
            total_failures=0,
            total_timeouts=0,
            total_completions=0,
            recovery_exhausted=False,
            fatal_error=None
        )


def main():

    # -------------------------------------------------
    # Output isolation
    # -------------------------------------------------

    expected = {

        (False, False):
            "async_spatial_regression",

        (True, False):
            "async_spatial_regression_adaptive",

        (False, True):
            "async_spatial_regression_recoverable",

        (True, True):
            "async_spatial_regression_adaptive_recoverable"

    }

    directories = []

    for modes, name in expected.items():

        path = output_root(*modes)

        check(
            "Output directory " + name,
            path == Path("data") / name
        )

        directories.append(path)

    check(
        "All four output directories isolated",
        len(set(directories)) == 4
    )


    # -------------------------------------------------
    # Pipeline selection
    # -------------------------------------------------

    with create_pipeline() as worker:

        check(
            "Original pipeline remains default",
            type(worker) is PlanningPipeline
        )

    with create_pipeline(True) as worker:

        check(
            "Recoverable pipeline selected",
            isinstance(
                worker,
                RecoverablePlanningPipeline
            )
        )

        check(
            "Default hard timeout preserved",
            worker.watchdog.parameters.hard_timeout_s
            == 40.
        )

        check(
            "Default retry delay preserved",
            worker.watchdog.parameters.retry_delay_s
            == 2.
        )

        check(
            "Default recovery limit preserved",
            worker.watchdog.parameters
            .maximum_consecutive_recoveries == 3
        )


    # -------------------------------------------------
    # Custom timeout configuration
    # -------------------------------------------------

    parameters = WorkerTimeoutParameters(
        hard_timeout_s=5.,
        retry_delay_s=.5,
        maximum_consecutive_recoveries=2
    )

    with create_pipeline(
        True,
        parameters
    ) as worker:

        check(
            "Custom timeout configuration propagated",
            worker.watchdog.parameters == parameters
        )


    # -------------------------------------------------
    # Continuous navigation diagnostic integration
    # -------------------------------------------------

    active, wind, original_worker, old = setup()

    worker = DiagnosticWorker()

    initial_time = active.vessel.time

    initial_vessel = active.vessel

    initial_battery = active.vessel.battery

    result = execute_navigation(
        active,
        wind,
        worker,
        deadline=initial_time + .3,
        interval=old.interval,
        latency=old.latency,
        policy=old.policy,
        **old.settings
    )

    check(
        "Navigation advances with recovery interface",
        active.vessel.time > initial_time
    )

    check(
        "Navigation integration step bounds preserved",
        all(
            0 <= step["dt"] <= .1 + 1e-8
            for step in result["steps"]
        )
    )

    check(
        "Original vessel identity preserved",
        active.vessel is initial_vessel
    )

    check(
        "Original battery identity preserved",
        active.vessel.battery is initial_battery
    )

    check(
        "Worker summary exported",
        result["worker_summary"] is not None
        and result["worker_summary"]["generation"] == 0
    )

    check(
        "Worker events exported",
        isinstance(
            result["worker_events"],
            list
        )
    )

    check(
        "Worker event list isolated",
        result["worker_events"] is not worker.events
    )

    check(
        "Existing latency diagnostics preserved",
        "latency_history" in result
        and "latency_estimator" in result
    )


    # -------------------------------------------------
    # Original navigation compatibility
    # -------------------------------------------------

    active, wind, worker, old = setup()

    result = execute_navigation(
        active,
        wind,
        worker,
        deadline=active.vessel.time + .3,
        interval=old.interval,
        latency=old.latency,
        policy=old.policy,
        **old.settings
    )

    check(
        "Original navigation remains compatible",
        len(result["steps"]) > 0
    )

    check(
        "Original pipeline has no recovery summary",
        result["worker_summary"] is None
    )

    check(
        "Original pipeline has no recovery events",
        result["worker_events"] == []
    )

    print()
    print(
        "ALL RECOVERABLE NAVIGATION "
        "INTEGRATION TESTS PASSED"
    )


if __name__ == "__main__":

    main()
