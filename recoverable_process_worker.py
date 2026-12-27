
"""Simulation-only recoverable background process worker."""

from concurrent.futures import (
    ProcessPoolExecutor,
    ThreadPoolExecutor
)
from multiprocessing import get_context
from time import perf_counter
from copy import deepcopy
from threading import Thread
from math import isfinite

from worker_timeout_policy import (
    WorkerTimeoutParameters,
    WorkerWatchdog
)


def create_process_pool():

    return ProcessPoolExecutor(
        max_workers=1,
        mp_context=get_context("spawn")
    )


def shutdown_process_pool(pool, force=False):

    if pool is None:
        return

    # Python 3.14 kill_workers() uses shutdown(wait=False).
    # Retain the manager-thread reference before that call.

    manager_thread = getattr(
        pool,
        "_sailwint_shutdown_manager",
        None
    )

    if manager_thread is None:

        manager_thread = getattr(
            pool,
            "_executor_manager_thread",
            None
        )

        pool._sailwint_shutdown_manager = manager_thread

    if force:

        pool.kill_workers()

    else:

        pool.shutdown(
            wait=True,
            cancel_futures=True
        )

    if manager_thread is not None:

        manager_thread.join()

        if manager_thread.is_alive():

            raise RuntimeError(
                "Process executor manager still alive"
            )

    pool._sailwint_shutdown_manager = None


def replace_process_pool(old_pool):

    # Executed exclusively in the management thread.

    shutdown_process_pool(
        old_pool,
        force=True
    )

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
        self._closing = False
        self._cleanup_thread = None
        self._cleanup_error = None
        self._cleanup_complete = False
        self._recovery_pool = None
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

        if self._closing:
            return "CLOSING"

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

        if self._closing or self._closed:

            raise RuntimeError(
                f"Worker unavailable: {self.state}"
            )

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

        self._recovery_pool = old_pool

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

            self._recovery_pool = None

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

        self._recovery_pool = None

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

        if self._closing or self._closed:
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

    def _cleanup_resources(self):

        try:

            # Recovery owns the old pool until its
            # management operation has completed.

            if self._recovery is not None:

                future = self._recovery

                try:

                    replacement_pool = future.result()

                except Exception as exc:

                    self._fatal_error = repr(exc)

                    self._record(
                        "RECOVERY_FAILED",
                        reason=self._fatal_error
                    )

                    # Keep the old pool for cleanup.

                else:

                    self._pool = replacement_pool

                    # Successful recovery has already
                    # confirmed old executor cleanup.

                    self._recovery_pool = None

                self._recovery = None

            # Handle a failed recovery without losing
            # the original process pool.

            if self._recovery_pool is not None:

                shutdown_process_pool(
                    self._recovery_pool,
                    force=True
                )

                self._recovery_pool = None

            # Shut down the current optimizer pool.

            if self._pool is not None:

                shutdown_process_pool(
                    self._pool,
                    force=self._future is not None
                )

                self._pool = None

            # Recovery manager must also be stopped.

            self._manager.shutdown(
                wait=True,
                cancel_futures=True
            )

            # Discard unpublished optimization results.

            self._future = None
            self._job = None

            # Shutdown is cancellation, not a successful
            # optimization or a watchdog timeout.

            if self.watchdog.busy:

                self.watchdog._clear_request()

            self._cleanup_complete = True

        except BaseException as exc:

            # Preserve remaining ownership.
            # A subsequent close can retry cleanup.

            self._cleanup_error = repr(exc)

    def close(self, timeout=None):

        # None preserves the original blocking API.
        # Explicit finite timeouts bound caller waiting.

        if timeout is not None:

            if (
                isinstance(timeout, bool)
                or not isinstance(timeout, (int, float))
                or not isfinite(timeout)
                or timeout < 0
            ):

                raise ValueError("Invalid shutdown timeout")

        if self._closed:
            return True

        self._closing = True

        if (
            self._cleanup_thread is None
            or (
                not self._cleanup_thread.is_alive()
                and not self._cleanup_complete
            )
        ):

            self._cleanup_error = None

            self._cleanup_thread = Thread(
                target=self._cleanup_resources,
                name="optimizer-cleanup",
                daemon=False
            )

            self._cleanup_thread.start()

        self._cleanup_thread.join(timeout=timeout)

        if self._cleanup_thread.is_alive():

            return False

        if not self._cleanup_complete:

            raise RuntimeError(
                "Optimizer cleanup failed: "
                + str(self._cleanup_error)
            )

        self._cleanup_thread = None

        self._closed = True
        self._closing = False

        self._record("CLOSED")

        return True

    def __enter__(self):

        return self

    def __exit__(self, *args):

        self.close()
