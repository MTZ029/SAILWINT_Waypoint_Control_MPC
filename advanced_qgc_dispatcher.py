"""Single-owner asynchronous adapter dispatcher; simulation only."""
from concurrent.futures import ThreadPoolExecutor
from math import isfinite
from copy import deepcopy
from advanced_qgc_adapter import AdvancedQGCAdapter


class AdvancedQGCDispatcher:
    """One communication-thread caller. Never wait on returned futures in its loop."""
    def __init__(self, factory=AdvancedQGCAdapter,
                 *, command_timeout=5.0):
        timeout = float(command_timeout)
        if not isfinite(timeout) or timeout <= 0:
            raise ValueError('Invalid command timeout')
        self._command_timeout = timeout
        self._command_uncertain = False
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='qgc-owner')
        self._adapter = None
        self._factory = factory
        self._pending = None
        self._closing = False
        self._closed = False
        self._snapshot = {'status': 'IDLE', 'simulation_only': True}
        self._diagnostics = {}

    def _execute(self, name, args):
        if self._adapter is None:
            self._adapter = self._factory()
        adapter = self._adapter
        result = getattr(adapter, name)(*args)
        # Navigation commands return futures; wait only on the owner thread.
        if name in ('start', 'pause', 'resume', 'abort') and hasattr(result, 'result'):
            try:
                result = result.result(
                    timeout=self._command_timeout
                )
            except TimeoutError as exc:
                self._command_uncertain = True
                raise TimeoutError(
                    f'{name} acknowledgement timed out; '
                    'execution unconfirmed; shutdown required'
                ) from exc
        state = adapter.get_state()
        diagnostics = adapter.get_diagnostics()
        return result, state, diagnostics

    def submit(self, name, *args):
        if name not in ('prepare', 'poll', 'start', 'pause', 'resume', 'abort', 'retire', 'close'):
            raise ValueError('Unsupported operation')
        if self._closed or self._pending is not None or (self._closing and name != 'close'):
            raise RuntimeError('Dispatcher busy or closed')
        if self._command_uncertain and name != 'close':
            raise RuntimeError(
                'Command execution uncertain; shutdown required'
            )
        if name == 'close':
            self._closing = True
        self._pending = (name, self._pool.submit(self._execute, name, deepcopy(args)))

    @property
    def busy(self):
        return self._pending is not None

    @property
    def pending_operation(self):
        if self._pending is None:
            return None
        return self._pending[0]

    def collect(self):
        """Return None until completion, otherwise (operation, result, error)."""
        if self._pending is None or not self._pending[1].done():
            return None
        name, future = self._pending
        self._pending = None
        try:
            result, state, diagnostics = future.result()
        except Exception as exc:
            return name, None, repr(exc)
        self._snapshot, self._diagnostics = state, diagnostics
        if name == 'close' and result is True:
            self._closed = True
            self._pool.shutdown(wait=False)
        return name, result, None

    def get_state(self):
        return deepcopy(self._snapshot)

    def get_diagnostics(self):
        return deepcopy(self._diagnostics)
