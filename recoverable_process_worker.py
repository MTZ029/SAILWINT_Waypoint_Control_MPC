
"""Simulation-only recoverable background process worker."""

from concurrent.futures import (
    ProcessPoolExecutor,
    ThreadPoolExecutor
)
from multiprocessing import get_context
from time import perf_counter
from copy import deepcopy

from worker_timeout_policy import (
    WorkerTimeoutParameters,
    WorkerWatchdog
)


def create_process_pool():

    return ProcessPoolExecutor(
        max_workers=1,
        mp_context=get_context("spawn")
    )


def replace_process_pool(old_pool):

    # Executed exclusively in the management thread.
    # Python 3.14 public process termination API.

    old_pool.kill_workers()

    return create_process_pool()


class RecoverableProcessWorker:

    def __init__(
        self,
        task,
        parameters=WorkerTimeoutParameters()
    ):

        if not callable(task):
            raise TypeError("Invalid worker task")

        self.task = task

        self.watchdog = WorkerWatchdog(parameters)

        self._pool = create_process_pool()

        self._manager = ThreadPoolExecutor(
            max_workers=1,
            thread_name_prefix="worker-recovery"
        )

        self._future = None
        self._job = None
        self._recovery = None

        self._closed = False
        self._fatal_error = None

        self.generation = 0

        self.events = []

    def _record(self, status, **fields):

        self.events.append(dict(
            wall_time_s=perf_counter(),
            status=status,
            generation=self.generation,
            **fields
        ))

    @property
    def state(self):

        if self._closed:
            return "CLOSED"

        if self._recovery is not None:
            return "RECOVERING"

        if (
            self._fatal_error is not None
            or self.watchdog.recovery_exhausted
        ):
            return "EXHAUSTED"

        if self._future is not None:
            return "RUNNING"

        if not self.watchdog.can_submit():
            return "COOLDOWN"

        return "IDLE"

    def can_submit(self):

        return self.state == "IDLE"

    def submit(self, job):

        self._collect_recovery()

        if not self.can_submit():
            raise RuntimeError(
                f"Worker unavailable: {self.state}"
            )

        request_id = job.request_id

        copied_job = deepcopy(job)

        self.watchdog.start(request_id)

        self._job = copied_job

        try:

            self._future = self._pool.submit(
                self.task,
                copied_job
            )

        except Exception as exc:

            self.watchdog.fail(request_id)

            self._job = None

            self._begin_recovery(
                request_id,
                repr(exc)
            )

            raise

        self._record(
            "SUBMITTED",
            request_id=request_id
        )

    def _identity(self, job):

        identity = dict(
            request_id=job.request_id
        )

        for field in (
            "mission_version",
            "forecast_revision"
        ):

            if hasattr(job, field):

                identity[field] = getattr(
                    job,
                    field
                )

        return identity

    def _begin_recovery(
        self,
        request_id,
        reason
    ):

        if self._recovery is not None:
            raise RuntimeError(
                "Recovery already in progress"
            )

        old_pool = self._pool

        self._pool = None

        self._record(
            "RECOVERY_STARTED",
            request_id=request_id,
            reason=reason
        )

        try:

            self._recovery = self._manager.submit(
                replace_process_pool,
                old_pool
            )

        except Exception as exc:

            self._pool = old_pool

            self._fatal_error = repr(exc)

            self._record(
                "RECOVERY_FAILED",
                reason=self._fatal_error
            )

    def _collect_recovery(self):

        if self._recovery is None:
            return

        if not self._recovery.done():
            return

        future = self._recovery

        self._recovery = None

        try:

            self._pool = future.result()

        except Exception as exc:

            self._fatal_error = repr(exc)

            self._record(
                "RECOVERY_FAILED",
                reason=self._fatal_error
            )

            return

        self.generation += 1

        self._record("RECOVERY_COMPLETED")

    def _failure_result(
        self,
        status,
        reason,
        timed_out=False
    ):

        job = self._job

        identity = self._identity(job)

        elapsed = self.watchdog.fail(
            job.request_id,
            timed_out=timed_out
        )

        failed_generation = self.generation

        # Discard the failed future permanently.
        self._future = None
        self._job = None

        self._record(
            status,
            reason=reason,
            latency_seconds=elapsed,
            **identity
        )

        self._begin_recovery(
            job.request_id,
            reason
        )

        return dict(
            identity,
            status=status,
            reason=reason,
            latency_seconds=elapsed,
            worker_generation=failed_generation,
            recovery_started=True
        )

    def poll(self):

        if self._closed:
            return None

        self._collect_recovery()

        if self._future is None:
            return None

        # A completed result is collected before checking
        # the timeout. The supervisor still determines
        # whether its activation time remains valid.

        if self._future.done():

            try:

                result = self._future.result()

                if not isinstance(result, dict):
                    raise TypeError(
                        "Worker result must be a dictionary"
                    )

                identity = self._identity(self._job)

                for key, expected in identity.items():

                    actual = result.get(key)

                    if (
                        type(actual) is not type(expected)
                        or actual != expected
                    ):

                        raise RuntimeError(
                            f"Worker identity mismatch: {key}"
                        )

                if result.get("status") == "ERROR":

                    raise RuntimeError(
                        result.get("reason")
                        or "Worker reported an error"
                    )

            except Exception as exc:

                return self._failure_result(
                    "ERROR",
                    repr(exc)
                )

            elapsed = self.watchdog.complete(
                self._job.request_id
            )

            result = dict(result)

            result["latency_seconds"] = elapsed

            result["worker_generation"] = (
                self.generation
            )

            self._record(
                "COMPLETED",
                request_id=self._job.request_id,
                worker_status=result.get("status"),
                latency_seconds=elapsed
            )

            self._future = None
            self._job = None

            return result

        if self.watchdog.timed_out():

            return self._failure_result(
                "TIMEOUT",
                "Hard worker timeout exceeded",
                timed_out=True
            )

        return None

    def get_summary(self):

        return dict(
            state=self.state,
            generation=self.generation,
            fatal_error=self._fatal_error,
            **self.watchdog.get_summary()
        )

    def close(self):

        if self._closed:
            return

        self._closed = True

        try:

            # Shutdown is intentionally outside
            # the real-time navigation loop.

            if self._recovery is not None:

                future = self._recovery

                self._recovery = None

                self._pool = future.result()

            if self._pool is not None:

                if self._future is not None:

                    self._pool.kill_workers()

                else:

                    self._pool.shutdown(
                        wait=True,
                        cancel_futures=True
                    )

        finally:

            self._future = None
            self._job = None
            self._pool = None

            self._manager.shutdown(
                wait=True,
                cancel_futures=True
            )

    def __enter__(self):

        return self

    def __exit__(self, *args):

        self.close()
