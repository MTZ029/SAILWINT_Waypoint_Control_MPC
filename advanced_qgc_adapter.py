"""Simulation-only lifecycle bridge. Public methods owned by one caller thread."""
from concurrent.futures import ThreadPoolExecutor
from math import isfinite
from time import monotonic
from advanced_qgc_preparation_process import PreparationProcess
from copy import deepcopy
from advanced_qgc_mission import MissionConfig, prepare_mission
from advanced_vessel_worker import AdvancedVesselWorker
from recoverable_planning_pipeline import RecoverablePlanningPipeline


class AdvancedQGCAdapter:
    def __init__(self, prepare=prepare_mission,
                 optimizer_factory=RecoverablePlanningPipeline,
                 *, preparation_mode=None):

        if preparation_mode is None:
            preparation_mode = (
                'PROCESS' if prepare is prepare_mission
                else 'THREAD'
            )

        if preparation_mode not in ('PROCESS', 'THREAD'):
            raise ValueError('Invalid preparation mode')

        self._prepare = prepare
        self._factory = optimizer_factory
        self._preparation_mode = preparation_mode
        self._process = None
        self._executor = None
        self._closing = False
        self._retiring = False

        if preparation_mode == 'PROCESS':
            self._process = PreparationProcess(prepare)
        else:
            self._executor = ThreadPoolExecutor(
                max_workers=1,
                thread_name_prefix='mission-preparation'
            )

        self._job = None
        self._prepared = None
        self._worker = None
        self._optimizer = None
        self._status = 'IDLE'
        self._reason = ''
        self._discard = False
        self._closed = False

    @property
    def preparation_pending(self):
        if self._process is not None:
            return self._process.pending

        return self._job is not None

    @property
    def preparation_mode(self):
        return self._preparation_mode

    def poll(self):
        if self._closing or self._retiring:
            return self.get_state()

        if self._process is not None:
            if self._discard and self._process.pending:
                self._process.cancel(timeout=0.05)
                return self.get_state()

            result = self._process.collect()

            if result is not None and not self._discard:
                success, payload = result

                if success:
                    self._prepared = payload
                    self._status = 'READY'
                    self._reason = ''
                else:
                    self._prepared = None
                    self._status = 'FAILED'
                    self._reason = str(payload)

            return self.get_state()

        if self._job is not None and self._job.done():
            job, self._job = self._job, None
            try:
                prepared = job.result()
            except Exception as exc:
                if not self._discard:
                    self._status, self._reason = 'FAILED', repr(exc)
            else:
                if not self._discard:
                    self._prepared = prepared
                    self._status = 'READY'
        return self.get_state()

    def prepare(self, config):
        if self._retiring:
            raise RuntimeError('Retirement incomplete')
        if (self._closed or self._closing
                or self.preparation_pending
                or self._worker is not None
                or self._optimizer is not None):
            raise RuntimeError('Adapter busy or closed; retire previous mission first')
        if self._status not in ('IDLE', 'READY', 'FAILED', 'ABORTED'):
            raise RuntimeError('Cannot prepare in current state')
        if not isinstance(config, MissionConfig):
            raise TypeError('Expected MissionConfig')
        self._prepared = None
        self._discard = False
        self._reason = ''
        try:
            if self._process is not None:
                self._process.submit(config)
            else:
                self._job = self._executor.submit(
                    self._prepare, config
                )

        except Exception as exc:
            self._status = 'FAILED'
            self._reason = repr(exc)
            raise

        self._status = 'PREPARING'

    def start(self):
        if self._retiring:
            raise RuntimeError('Retirement incomplete')
        if (self._closed or self._closing
                or self._status != 'READY'
                or self.preparation_pending
                or self._worker is not None
                or self._optimizer is not None):
            raise RuntimeError('No ready mission')
        p = self._prepared
        self._optimizer = self._factory()
        import os
        from adaptive_latency import LatencyParameters

        profile = os.environ.get(
            "SAILWINT_MPC_TIMING_PROFILE", "standard"
        ).strip().lower()

        if profile == "standard":
            timing = dict(interval=30., latency=15.)
        elif profile == "long":
            timing = dict(
                interval=60.,
                latency=35.,
                adaptive_latency=True,
                latency_parameters=LatencyParameters(
                    initial_horizon=35.,
                    minimum_horizon=3.,
                    maximum_horizon=45.,
                    margin=5.,
                    replanning_interval=60.
                )
            )
        else:
            raise ValueError("Unknown MPC timing profile")

        print(
            "MPC TIMING PROFILE:", profile,
            "| interval:", timing["interval"],
            "| initial horizon:", timing["latency"],
            flush=True
        )

        self._worker = AdvancedVesselWorker(
            self._optimizer,
            threshold_wh=.05,
            **timing
        )
        self._status = 'STARTING'
        return self._worker.start_mission(p.vessel, p.legs, p.config.wind, p.config.deadline_s)

    def pause(self):
        return self._command('pause')

    def resume(self):
        return self._command('resume')

    def _command(self, name):
        if self._retiring:
            raise RuntimeError('Retirement incomplete')
        if self._closed or self._closing or self._worker is None:
            raise RuntimeError('No navigation worker')
        return getattr(self._worker, name)()

    def abort(self):
        if self._retiring:
            raise RuntimeError('Retirement incomplete')
        if self._closed or self._closing:
            raise RuntimeError('Adapter closed or closing')
        if self._worker is not None:
            return self._command('abort')
        if self._status in ('PREPARING', 'READY'):
            self._discard = True
            self._prepared = None
            self._status = 'ABORTED'
            if self._process is not None:
                if self._process.pending:
                    self._process.cancel(timeout=0.05)
            elif self._job is not None:
                self._job.cancel()

            return True
        return False

    def get_state(self):
        if self._closing and not self._closed:
            return dict(
                status='CLOSING',
                reason=self._reason,
                simulation_only=True,
                preparation_pending=self.preparation_pending
            )

        if self._retiring:
            return dict(
                status='RETIRING',
                reason=self._reason,
                simulation_only=True,
                preparation_pending=self.preparation_pending
            )
        if self._worker is not None:
            state = self._worker.get_state()
            if state['status'] == 'IDLE' and self._status == 'STARTING':
                state['status'] = 'STARTING'
            return state
        return dict(status=self._status, reason=self._reason, simulation_only=True, preparation_pending=self.preparation_pending)

    def get_diagnostics(self):
        return self._worker.get_diagnostics() if self._worker else {}

    def retire(self, timeout=5.):
        """Retire a mission without releasing unfinished resources."""

        if isinstance(timeout, bool):
            raise ValueError('Invalid retirement timeout')

        timeout = float(timeout)

        if not isfinite(timeout) or timeout < 0:
            raise ValueError('Invalid retirement timeout')

        if self._closed or self._closing:
            raise RuntimeError('Adapter closed or closing')

        if self.preparation_pending:
            raise RuntimeError(
                'Abort and drain preparation before retirement'
            )

        if not self._retiring:
            if self._worker is not None:
                if self._worker.get_state()['status'] not in (
                    'SUCCESS', 'FAILED', 'ABORTED', 'CLOSED'
                ):
                    raise RuntimeError(
                        'Abort active mission before retirement'
                    )

        deadline = monotonic() + timeout

        def remaining():
            return max(0.0, deadline - monotonic())

        self._retiring = True
        self._discard = True
        self._prepared = None

        if self._worker is not None:
            try:
                stopped = self._worker.close(remaining())
            except Exception as exc:
                self._reason = (
                    'Navigation retirement failed: ' + repr(exc)
                )
                return False

            if stopped is not True:
                self._reason = 'Navigation retirement incomplete'
                return False

            self._worker = None

        if not self._close_optimizer(remaining()):
            return False

        self._retiring = False
        self._reason = ''
        self._status = 'IDLE'

        return True

    def _close_optimizer(self, timeout):
        """Release the optimizer only after confirmed cleanup."""

        if self._optimizer is None:
            return True

        try:
            stopped = self._optimizer.close(timeout=timeout)
        except Exception as exc:
            self._reason = (
                'Optimizer shutdown failed: ' + repr(exc)
            )
            return False

        if stopped is not True:
            self._reason = 'Optimizer shutdown incomplete'
            return False

        self._optimizer = None

        return True

    def close(self, timeout=5.):
        """Shutdown attempt; retain ownership until cleanup completes."""

        if isinstance(timeout, bool):
            raise ValueError('Invalid shutdown timeout')

        timeout = float(timeout)

        if not isfinite(timeout) or timeout < 0:
            raise ValueError('Invalid shutdown timeout')

        if self._closed:
            return True

        deadline = monotonic() + timeout

        def remaining():
            return max(0.0, deadline - monotonic())

        self._closing = True
        self._retiring = False
        self._discard = True
        self._prepared = None

        # Stop preparation first.
        if self._process is not None:
            if not self._process.close(remaining()):
                self._reason = 'Preparation shutdown incomplete'
                return False

        elif self._job is not None:
            self._job.cancel()

            if not self._job.done():
                self._reason = 'Test preparation still running'
                return False

            self._job = None

        if self._executor is not None:
            self._executor.shutdown(
                wait=False,
                cancel_futures=True
            )
            self._executor = None

        # Stop navigation before releasing its optimizer.
        if self._worker is not None:
            if not self._worker.close(remaining()):
                self._reason = 'Navigation shutdown incomplete'
                return False

            self._worker = None

        # Preserve ownership until optimizer cleanup is confirmed.
        if not self._close_optimizer(remaining()):
            return False

        self._closed = True
        self._closing = False
        self._reason = ''
        self._status = 'CLOSED'

        return True
