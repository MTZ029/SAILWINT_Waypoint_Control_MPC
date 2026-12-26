
"""Simulation-only recoverable MPC planning pipeline."""

from async_planning_pipeline import run_pipeline

from recoverable_process_worker import (
    RecoverableProcessWorker
)

from worker_timeout_policy import (
    WorkerTimeoutParameters
)


class RecoverablePlanningPipeline(
    RecoverableProcessWorker
):

    def __init__(
        self,
        parameters=WorkerTimeoutParameters()
    ):

        super().__init__(
            task=run_pipeline,
            parameters=parameters
        )
