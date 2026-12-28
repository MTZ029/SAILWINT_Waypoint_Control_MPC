
"""Background advanced vessel navigation worker.

Simulation only.

The navigation thread exclusively owns the MPC session.
Optimization worker cleanup is managed externally.
"""

import math
import threading
import time

from copy import deepcopy
from queue import Queue, Empty
from concurrent.futures import Future

from advanced_mpc_session import AdvancedMPCSession
from advanced_mpc_diagnostics import compact


class AdvancedVesselWorker:

    def __init__(
        self,
        optimization_worker,
        period=0.1,
        **session_settings
    ):

        if not math.isclose(
            period, 0.1,
            rel_tol=0.0,
            abs_tol=1e-12
        ):
            raise ValueError(
                "Advanced navigation requires a 0.1 s period"
            )

        self.period = period

        self._optimization_worker = optimization_worker
        self._session_settings = deepcopy(session_settings)

        self._commands = Queue()
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._stopped = threading.Event()

        self._accepting = True
        self._session = None

        self._snapshot = {
            "status": "IDLE",
            "simulation_only": True
        }

        self._diagnostics = {}

        self._metrics = dict(
            ticks=0,
            running_ticks=0,
            overruns=0,
            maximum_tick_seconds=0.0,
            maximum_lateness_seconds=0.0,
            deadline_misses=0,
            maximum_response_seconds=0.0,
            last_tick_seconds=0.0,
            last_lateness_seconds=0.0,
            last_response_seconds=0.0
        )

        self._thread = threading.Thread(
            target=self._run,
            name="SAILWINT-Advanced-Navigation",
            daemon=False
        )

        self._thread.start()

    @property
    def is_alive(self):

        return self._thread.is_alive()

    def wait_ready(self, timeout=5.0):

        return self._ready.wait(timeout)

    def _submit(self, command, *args):

        future = Future()

        with self._lock:

            if not self._accepting:

                future.set_exception(
                    RuntimeError("Worker is closing or closed")
                )

                return future

            self._commands.put(
                (command, args, future)
            )

        return future

    def start_mission(
        self,
        vessel,
        legs,
        wind,
        deadline
    ):

        return self._submit(
            "START",
            deepcopy(vessel),
            deepcopy(tuple(legs)),
            deepcopy(wind),
            deadline
        )

    def pause(self):

        return self._submit("PAUSE")

    def resume(self):

        return self._submit("RESUME")

    def abort(self):

        return self._submit("ABORT")

    def update_wind(self, wind):

        return self._submit(
            "WIND",
            deepcopy(wind)
        )

    def get_state(self):

        with self._lock:

            return deepcopy(self._snapshot)

    def get_diagnostics(self):

        with self._lock:

            return deepcopy(self._diagnostics)

    def _prepare_snapshot(self):

        return (
            self._session.get_state(),
            self._session.get_diagnostics()
        )

    def _publish(self, prepared=None):

        if prepared is None:
            prepared = self._prepare_snapshot()

        state, diagnostics = prepared
        state["mpc_diagnostics"] = compact(diagnostics)

        state["navigation_metrics"] = (
            deepcopy(self._metrics)
        )

        with self._lock:

            self._snapshot = state
            self._diagnostics = diagnostics

    def _execute(self, command, args):

        if command == "START":

            return self._session.start(*args)

        if command == "PAUSE":

            return self._session.pause()

        if command == "RESUME":

            return self._session.resume()

        if command == "ABORT":

            return self._session.abort()

        if command == "WIND":

            return self._session.update_wind(*args)

        raise ValueError(
            f"Unknown command: {command}"
        )

    def _handle_command(self, item):

        command, args, future = item

        if not future.set_running_or_notify_cancel():
            return

        try:

            result = self._execute(
                command,
                args
            )

            # Publish the updated state before
            # acknowledging command completion.
            self._publish()

        except Exception as exc:

            future.set_exception(exc)

        else:

            future.set_result(
                deepcopy(result)
            )

    def _drain_remaining_commands(self):

        while True:

            try:

                _, _, future = (
                    self._commands.get_nowait()
                )

            except Empty:

                return

            if future.set_running_or_notify_cancel():

                future.set_exception(
                    RuntimeError("Navigation worker stopped")
                )

    def _run(self):

        failure = None

        try:

            self._session = AdvancedMPCSession(
                self._optimization_worker,
                **self._session_settings
            )

            self._publish()
            self._ready.set()

            next_tick = time.monotonic() + self.period

            while not self._stopped.is_set():

                now = time.monotonic()

                if now >= next_tick:

                    lateness = max(
                        0.0,
                        now - next_tick
                    )

                    self._metrics[
                        "maximum_lateness_seconds"
                    ] = max(
                        self._metrics[
                            "maximum_lateness_seconds"
                        ],
                        lateness
                    )

                    running = (
                        self._session.status == "RUNNING"
                    )

                    started = time.monotonic()

                    self._session.tick(self.period)

                    self._metrics["ticks"] += 1

                    if running:

                        self._metrics[
                            "running_ticks"
                        ] += 1

                    prepared = self._prepare_snapshot()

                    finished_computation = time.monotonic()

                    elapsed = finished_computation - started

                    response = (
                        finished_computation - next_tick
                    )

                    self._metrics[
                        "last_tick_seconds"
                    ] = elapsed

                    self._metrics[
                        "last_lateness_seconds"
                    ] = lateness

                    self._metrics[
                        "last_response_seconds"
                    ] = response

                    self._metrics[
                        "maximum_tick_seconds"
                    ] = max(
                        self._metrics[
                            "maximum_tick_seconds"
                        ],
                        elapsed
                    )

                    self._metrics[
                        "maximum_response_seconds"
                    ] = max(
                        self._metrics[
                            "maximum_response_seconds"
                        ],
                        response
                    )

                    if elapsed > self.period:

                        self._metrics["overruns"] += 1

                    if response > self.period:

                        self._metrics["deadline_misses"] += 1

                    self._publish(prepared)

                    next_tick += self.period

                    # Avoid rapid catch-up integration
                    # after a scheduling delay.
                    finished = time.monotonic()

                    if next_tick <= finished:

                        next_tick = (
                            finished + self.period
                        )

                    continue

                timeout = max(
                    0.0,
                    next_tick - now
                )

                try:

                    item = self._commands.get(
                        timeout=timeout
                    )

                except Empty:

                    continue

                if self._stopped.is_set():

                    _, _, future = item

                    if future.set_running_or_notify_cancel():

                        future.set_exception(
                            RuntimeError(
                                "Navigation worker stopping"
                            )
                        )

                    break

                self._handle_command(item)

        except Exception as exc:

            failure = repr(exc)

        finally:

            with self._lock:

                self._accepting = False

            if self._session is not None:

                try:

                    self._session.close()
                    self._publish()

                except Exception as exc:

                    if failure is None:

                        failure = repr(exc)

            if failure is not None:

                with self._lock:

                    self._snapshot["status"] = "FAILED"

                    self._snapshot["worker_error"] = (
                        failure
                    )

            self._drain_remaining_commands()

            self._ready.set()
            self._stopped.set()

    def request_shutdown(self):

        with self._lock:

            self._accepting = False

        self._stopped.set()

    def close(self, timeout=5.0):

        self.request_shutdown()

        self._thread.join(timeout)

        return not self._thread.is_alive()
