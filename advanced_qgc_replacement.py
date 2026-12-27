"""Nonblocking mission replacement; single communication-thread owner."""

from copy import deepcopy
from collections import deque
from advanced_qgc_mission_bridge import UploadedMission


class MissionReplacementCoordinator:

    def __init__(self, dispatcher):
        self.dispatcher = dispatcher
        self.generation = 0
        self.backend_generation = None
        self.upload = None
        self.status = "IDLE"
        self.error = None
        self._command = None
        self._results = deque()
        self._closing = False
        self._abort_queued = None

    @property
    def ready(self):
        return (
            not self._closing
            and self._command is None
            and not self._results and self._abort_queued is None
            and self.status == "READY"
            and self.upload is not None
            and self.backend_generation == self.generation
            and not self.dispatcher.busy
            and self.dispatcher.get_state()["status"] == "READY"
        )

    def _accept(self, upload):
        if self._closing or self._command is not None or self._results or self._abort_queued is not None:
            raise RuntimeError("Execution command or shutdown pending")
        if self.dispatcher.busy:
            operation = self.dispatcher.pending_operation
            if operation not in (
                "prepare", "poll", "abort", "retire"
            ):
                raise RuntimeError(
                    "Mission replacement unavailable during "
                    + str(operation)
                )

        state = self.dispatcher.get_state()["status"]

        if state not in (
            "IDLE", "PREPARING", "READY", "FAILED", "ABORTED", "SUCCESS"
        ):
            raise RuntimeError("Mission replacement unavailable")

        if self.status == "ERROR":
            raise RuntimeError("Coordinator requires recovery")

        self.upload = deepcopy(upload)
        self.generation += 1
        self.error = None
        self.status = "REPLACING" if upload else "CLEARING"

        return self.generation

    def replace(self, upload):
        if not isinstance(upload, UploadedMission):
            raise TypeError("Expected UploadedMission")

        return self._accept(upload)

    def clear(self):
        return self._accept(None)

    def get_state(self):
        return self.dispatcher.get_state()

    def get_diagnostics(self):
        return self.dispatcher.get_diagnostics()

    def collect_command_result(self):
        return deepcopy(self._results.popleft()) if self._results else None

    def _request(self, name):
        if self._closing or self._command is not None or self._results or self._abort_queued is not None or self.status == "ERROR":
            raise RuntimeError("Command unavailable")
        state = self.get_state()["status"]
        allowed = {"start": ("READY",), "pause": ("RUNNING",), "resume": ("PAUSED",), "abort": ("PREPARING", "READY", "RUNNING", "PAUSED")}
        if state not in allowed[name] or self.backend_generation != self.generation or self.upload is None:
            raise RuntimeError("Command ineligible")
        if name == "start" and not self.ready:
            raise RuntimeError("Mission not ready")
        if self.dispatcher.busy and self.dispatcher.pending_operation != "poll":
            raise RuntimeError("Dispatcher busy")
        self._command = (name, self.generation, False)
        return True  # queued, not acknowledged

    def start(self): return self._request("start")
    def pause(self): return self._request("pause")
    def resume(self): return self._request("resume")
    def abort(self):
        if self._closing or self.status in ("ERROR", "CLOSED", "REPLACING", "CLEARING"):
            raise RuntimeError("Cancellation unavailable")
        if self._abort_queued is not None or (self._command and self._command[0] == "abort"):
            raise RuntimeError("Cancellation already pending")
        if self.upload is None or self.backend_generation != self.generation:
            raise RuntimeError("No current mission")
        if self.get_state()["status"] not in ("PREPARING", "READY", "STARTING", "RUNNING", "PAUSED"):
            raise RuntimeError("Cancellation ineligible")
        if self.dispatcher.busy and self.dispatcher.pending_operation not in ("prepare", "poll", "start", "pause", "resume"):
            raise RuntimeError("Cancellation unavailable during maintenance")
        self._abort_queued = self.generation
        if self._command is not None and not self._command[2]:
            name, generation, _ = self._command
            self._results.append(dict(command=name, generation=generation, accepted=False, error="Superseded by ABORT"))
            self._command = None
        return True

    def _reject_queued_abort(self, reason):
        if self._abort_queued is not None:
            self._results.append(dict(command="abort", generation=self._abort_queued, accepted=False, error=reason))
            self._abort_queued = None

    def close(self):
        self._closing = True

    def tick(self):
        try:
            result = self.dispatcher.collect()
            if result is not None:
                name, value, error = result
                if self._command is not None and self._command[2] and name == self._command[0]:
                    _, generation, _ = self._command
                    ok = error is None and (isinstance(value, dict) and value.get("status") == "RUNNING" if name == "start" else value is True)
                    self._results.append(dict(command=name, generation=generation, accepted=ok, error=error or (None if ok else "Command rejected")))
                    self._command = None
                    if error is not None:
                        self.status, self.error = "ERROR", error
                elif name == "close":
                    if error is not None or value is not True:
                        self.status, self.error = "ERROR", error or "Close incomplete"
                        self._closing = False
                    else:
                        self.status = "CLOSED"
                        self.upload = self.backend_generation = None
                    return self.status
                elif error is not None:
                    raise RuntimeError(error)
                elif name in ("abort", "retire") and value is not True:
                    raise RuntimeError(name + " rejected")
                elif name == "retire":
                    self.backend_generation = None
                elif name not in ("prepare", "poll", "abort"):
                    raise RuntimeError("Unexpected operation: " + name)
            if self.dispatcher.busy or self.status == "CLOSED":
                return self.status
            if self._closing:
                self._reject_queued_abort("Shutdown requested")
                if self._command is not None:
                    name, generation, _ = self._command
                    self._results.append(dict(command=name, generation=generation, accepted=False, error="Shutdown requested"))
                    self._command = None
                self.dispatcher.submit("close")
                self.status = "CLOSING"
                return self.status
            if self.status == "ERROR":
                self._reject_queued_abort("Backend error; cancellation unconfirmed")
                return self.status
            state = self.get_state()
            status = state["status"]
            if self._abort_queued is not None and self._command is None:
                if self._abort_queued != self.generation or self.backend_generation != self.generation:
                    self._reject_queued_abort("Mission identity changed")
                elif status not in ("PREPARING", "READY", "RUNNING", "PAUSED"):
                    self._reject_queued_abort("Cancellation unavailable in " + status)
                else:
                    self._command = ("abort", self._abort_queued, False)
                    self._abort_queued = None
            if self._command is not None:
                name, generation, submitted = self._command
                if submitted:
                    raise RuntimeError("Missing command completion")
                self.dispatcher.submit(name)
                self._command = (name, generation, True)
                self.status = "STARTING" if name == "start" else status
                return self.status
            obsolete = self.upload is None or self.backend_generation != self.generation
            if status == "IDLE":
                self.backend_generation = None
                if self.upload is None:
                    self.status = "IDLE"
                else:
                    self.dispatcher.submit("prepare", self.upload.config)
                    self.backend_generation = self.generation
                    self.status = "PREPARING"
            elif obsolete:
                self.status = "CLEARING" if self.upload is None else "REPLACING"
                if status in ("PREPARING", "READY"):
                    self.dispatcher.submit("abort")
                elif state.get("preparation_pending", False):
                    self.dispatcher.submit("poll")
                elif status in ("ABORTED", "FAILED", "SUCCESS"):
                    self.dispatcher.submit("retire")
                else:
                    raise RuntimeError("Unexpected obsolete state: " + status)
            elif status in ("PREPARING", "STARTING", "RUNNING", "PAUSED") or state.get("preparation_pending", False):
                self.status = status
                self.dispatcher.submit("poll")
            elif status in ("READY", "FAILED", "ABORTED", "SUCCESS"):
                self.status = status
                if status == "FAILED": self.error = state.get("reason")
            else:
                raise RuntimeError("Unexpected state: " + status)
        except Exception as exc:
            self._reject_queued_abort(repr(exc))
            if self._command is not None:
                name, generation, _ = self._command
                self._results.append(dict(command=name, generation=generation, accepted=False, error=repr(exc)))
                self._command = None
            self.status, self.error = "ERROR", repr(exc)
        return self.status
