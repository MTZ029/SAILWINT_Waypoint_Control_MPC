import multiprocessing as mp
import pickle
import os
import shutil
import tempfile

from pathlib import Path
from math import isfinite
from time import monotonic

from advanced_qgc_mission import prepare_mission


def _preparation_entry(config, destination, prepare):
    destination = Path(destination)
    temporary = destination.with_suffix(".tmp")

    try:
        prepared = prepare(config)
        payload = (True, prepared)

        # Verify serialization before publishing.
        encoded = pickle.dumps(
            payload,
            protocol=pickle.HIGHEST_PROTOCOL
        )

    except Exception as exc:
        encoded = pickle.dumps(
            (False, repr(exc)),
            protocol=pickle.HIGHEST_PROTOCOL
        )

    with temporary.open("wb") as stream:
        stream.write(encoded)

    os.replace(temporary, destination)


class PreparationProcess:
    """Single preparation job with explicit process ownership."""

    def __init__(self, prepare=prepare_mission):
        self._prepare = prepare
        self._context = mp.get_context("spawn")
        self._process = None
        self._directory = None
        self._destination = None
        self._closed = False
        self._discard = False

    @property
    def pid(self):
        if self._process is None:
            return None

        return self._process.pid

    @property
    def pending(self):
        return (
            self._process is not None
            or self._directory is not None
        )

    @property
    def alive(self):
        return (
            self._process is not None
            and self._process.is_alive()
        )

    def submit(self, config):
        if self._closed or self.pending:
            raise RuntimeError(
                "Preparation process busy or closed"
            )

        # Fail before spawning if the inputs cannot be serialized.
        pickle.dumps((config, self._prepare))

        self._discard = False

        self._directory = Path(
            tempfile.mkdtemp(prefix="sailwint-preparation-")
        )

        self._destination = (
            self._directory / "result.pkl"
        )

        process = self._context.Process(
            target=_preparation_entry,
            args=(
                config,
                str(self._destination),
                self._prepare
            ),
            name="sailwint-mission-preparation"
        )

        try:
            process.start()

        except BaseException:
            process.close()
            self._remove_files()
            raise

        self._process = process

    def _remove_files(self):

        if self._directory is None:
            self._destination = None
            return True

        try:
            shutil.rmtree(self._directory)

        except FileNotFoundError:
            if self._directory.exists():
                return False

        except OSError:
            return False

        self._directory = None
        self._destination = None

        return True

    def _release(self):

        if self._process is not None:

            if self._process.is_alive():
                raise RuntimeError(
                    'Cannot release a live preparation process'
                )

            self._process.join(timeout=0)
            self._process.close()
            self._process = None

        return self._remove_files()

    def collect(self):

        if self._process is None:

            if self._directory is not None:
                if not self._remove_files():
                    return None

                return (
                    False,
                    'Preparation result discarded after cleanup failure'
                )

            return None

        if self._process.is_alive():
            return None

        self._process.join(timeout=0)

        try:

            if self._discard:
                result = (
                    False,
                    'Preparation cancelled'
                )

            elif self._process.exitcode != 0:
                result = (
                    False,
                    'Preparation process exited: '
                    + str(self._process.exitcode)
                )

            elif not self._destination.exists():
                result = (
                    False,
                    'Preparation result missing'
                )

            else:

                with self._destination.open('rb') as handle:
                    result = pickle.load(handle)

                if (
                    not isinstance(result, tuple)
                    or len(result) != 2
                    or type(result[0]) is not bool
                ):
                    result = (
                        False,
                        'Invalid preparation result'
                    )

        except Exception as exc:

            result = (False, repr(exc))

        if not self._release():

            self._discard = True

            return None

        return result

    def cancel(self, timeout=5.):

        if isinstance(timeout, bool):
            raise ValueError(
                'Invalid cancellation timeout'
            )

        timeout = float(timeout)

        if not isfinite(timeout) or timeout < 0:
            raise ValueError(
                'Invalid cancellation timeout'
            )

        self._discard = True

        if self._process is None:
            return self._remove_files()

        deadline = monotonic() + timeout

        if self._process.is_alive():

            self._process.terminate()

            self._process.join(
                timeout=max(
                    0.0,
                    deadline - monotonic()
                ) / 2.0
            )

        if self._process.is_alive():

            self._process.kill()

            self._process.join(
                timeout=max(
                    0.0,
                    deadline - monotonic()
                )
            )

        if self._process.is_alive():
            return False

        return self._release()

    def close(self, timeout=5.):

        if isinstance(timeout, bool):
            raise ValueError(
                'Invalid shutdown timeout'
            )

        timeout = float(timeout)

        if not isfinite(timeout) or timeout < 0:
            raise ValueError(
                'Invalid shutdown timeout'
            )

        self._closed = True

        return self.cancel(timeout)
