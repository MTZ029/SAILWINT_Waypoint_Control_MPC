
"""Simulation-only fault injection for the genuine MPC pipeline."""

from dataclasses import dataclass
from time import sleep, perf_counter
from pathlib import Path
import json
import os

from async_planning_pipeline import run_pipeline


@dataclass(frozen=True)
class FaultInjectingTask:

    faults: tuple = ()
    marker_directory: str = ""

    def __call__(self, job):

        mode = dict(self.faults).get(
            job.request_id,
            "NORMAL"
        )

        # Record actual execution inside the child process.

        if self.marker_directory:

            directory = Path(self.marker_directory)

            directory.mkdir(
                parents=True,
                exist_ok=True
            )

            marker = dict(
                request_id=job.request_id,
                mission_version=job.mission_version,
                forecast_revision=job.forecast_revision,
                source_time=job.active.vessel.time,
                prediction_horizon=job.latency,
                mode=mode,
                pid=os.getpid(),
                wall_time_s=perf_counter()
            )

            path = directory / (
                f"request_{job.request_id}.json"
            )

            temporary = path.with_suffix(".tmp")

            temporary.write_text(
                json.dumps(marker, indent=2),
                encoding="utf-8"
            )

            temporary.replace(path)

        # Faults are restricted to the experimental process.

        if mode == "STALL":

            sleep(120.)

            raise RuntimeError(
                "Injected stall unexpectedly completed"
            )

        if mode == "EXCEPTION":

            raise RuntimeError(
                "Intentional MPC pipeline exception"
            )

        if mode == "CRASH":

            os._exit(17)

        if mode != "NORMAL":

            raise ValueError(
                f"Unknown experimental fault: {mode}"
            )

        # Execute the genuine, unchanged MPC pipeline.

        return run_pipeline(job)
