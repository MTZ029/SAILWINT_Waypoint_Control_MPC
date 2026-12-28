"""Rate-limited simulation-only route publication.

The caller supplies coherent snapshots and their mission generation.
No numerical control, worker threads or blocking receives occur here.
"""

import math
import time

from numbers import Real

from advanced_route_identity import extract_route_identity
from coordinate_transform import LocalCoordinateFrame
from mpc_route_transmitter import MPCRouteTransmitter


class AdvancedRoutePublisher:

    def __init__(
        self,
        *,
        port=14560,
        interval=0.5,
        clock=time.monotonic,
        transmitter=None,
    ):

        if (
            isinstance(interval, bool)
            or not isinstance(interval, Real)
            or not math.isfinite(interval)
            or interval <= 0
        ):
            raise ValueError("Invalid publication interval")

        if not callable(clock):
            raise ValueError("Invalid clock")

        self.interval = float(interval)
        self.clock = clock

        self.transmitter = (
            MPCRouteTransmitter(port=port)
            if transmitter is None
            else transmitter
        )

        self.closed = False

        self.generation = None
        self.highest_generation = None
        self.terminal_generation = None
        self.terminal_status = None
        self.pending_terminal_clear = False
        self.transport_exceptions = 0
        self.last_transport_error = None
        self.origin = None

        self.last_observed = None
        self.last_published = None
        self.last_publish_time = None
        self.last_clock = None

        self.active_watermark = None

        self.attempts = 0
        self.published = 0
        self.failures = 0
        self.suppressed = 0
        self.stale_rejections = 0
        self.invalid_rejections = 0
        self.generation_clears = 0

    @staticmethod
    def _frame(origin):

        if (
            not isinstance(origin, (tuple, list))
            or len(origin) != 2
        ):
            raise ValueError("Invalid mission origin")

        if any(
            isinstance(v, bool)
            or not isinstance(v, Real)
            or not math.isfinite(v)
            for v in origin
        ):
            raise ValueError("Invalid origin coordinates")

        normalized = tuple(float(v) for v in origin)

        return normalized, LocalCoordinateFrame(*normalized)

    @staticmethod
    def _event(identity):

        return (
            identity.generation,
            identity.status,
            identity.mission_version,
            identity.route_activations,
            identity.waypoint_index,
            identity.visible,
        )

    def _send(self, state, frame):

        self.attempts += 1

        try:

            success = self.transmitter.publish(
                state,
                frame,
            )

        except Exception as exc:

            self.transport_exceptions += 1
            self.last_transport_error = repr(exc)
            success = False

        if success:

            self.published += 1
            return True

        self.failures += 1
        return False

    def update(self, snapshot, generation, origin=None):
        """Return PUBLISHED, SUPPRESSED, STALE, INVALID,
        FAILED or CLOSED.

        A failed send is never recorded as a successful publication.
        """

        if self.closed:
            return "CLOSED"

        try:

            identity = extract_route_identity(
                snapshot,
                generation,
            )

            now = float(self.clock())

            if not math.isfinite(now):
                raise ValueError("Invalid clock value")

            if (
                self.last_clock is not None
                and now < self.last_clock
            ):
                raise ValueError("Clock moved backwards")

            normalized = None
            frame = None

            if origin is not None:

                normalized, frame = self._frame(origin)

            if identity.visible and frame is None:
                raise ValueError("Visible route requires origin")

        except (ValueError, TypeError, OverflowError):

            self.invalid_rejections += 1
            return "INVALID"

        if (
            self.highest_generation is not None
            and generation < self.highest_generation
        ):
            self.stale_rejections += 1
            return "STALE"

        changed_generation = (
            generation != self.generation
        )

        if not changed_generation:

            if (
                normalized is not None
                and self.origin is not None
                and normalized != self.origin
            ):
                self.invalid_rejections += 1
                return "INVALID"

            previous = self.active_watermark

            if (
                previous is not None
                and identity.time_s is not None
            ):

                if (
                    identity.time_s < previous.time_s
                    or identity.mission_version
                        < previous.mission_version
                    or identity.route_activations
                        < previous.route_activations
                    or identity.waypoint_index
                        < previous.waypoint_index
                ):
                    self.stale_rejections += 1
                    return "STALE"

        self.last_clock = now

        # Record the observed generation independently
        # of whether its boundary packet succeeds.

        if (
            self.highest_generation is None
            or generation > self.highest_generation
        ):

            self.highest_generation = generation
            self.terminal_generation = None
            self.terminal_status = None
            self.pending_terminal_clear = False

        terminal_states = (
            "SUCCESS",
            "FAILED",
            "ABORTED",
            "ERROR",
            "CLOSING",
            "CLOSED",
        )

        if identity.status in terminal_states:

            if self.terminal_generation != generation:

                self.pending_terminal_clear = True

            self.terminal_generation = generation
            self.terminal_status = identity.status

        if (
            self.terminal_generation == generation
            and identity.status in ("RUNNING", "PAUSED")
        ):

            self.stale_rejections += 1

            # If the previous terminal clear failed,
            # retry only the clear, never the active route.

            if self.pending_terminal_clear:

                clear_state = {
                    "status": self.terminal_status,
                    "time_s": 0.0,
                }

                if not self._send(clear_state, None):
                    return "FAILED"

                self.pending_terminal_clear = False

                if self.generation != generation:

                    self.generation = generation
                    self.origin = None
                    self.active_watermark = None
                    self.generation_clears += 1

                terminal_identity = extract_route_identity(
                    {
                        "simulation_only": True,
                        "status": self.terminal_status,
                    },
                    generation,
                )

                self.last_observed = terminal_identity
                self.last_published = terminal_identity
                self.last_publish_time = now

            return "STALE"

        if changed_generation:

            # Clear the previous displayed mission before
            # allowing a different generation to appear.

            if self.generation is not None:

                if not self._send(
                    {"status": "IDLE", "time_s": 0.0},
                    None,
                ):
                    return "FAILED"

                self.generation_clears += 1

            self.generation = generation
            self.origin = normalized

            self.last_observed = None
            self.last_published = None
            self.last_publish_time = None
            self.active_watermark = None

        elif self.origin is None and normalized is not None:

            self.origin = normalized

        self.last_observed = identity

        if identity.time_s is not None:
            self.active_watermark = identity

        urgent = (
            self.last_published is None
            or self._event(identity)
                != self._event(self.last_published)
        )

        due = (
            self.last_publish_time is None
            or now - self.last_publish_time >= self.interval
        )

        if (
            not urgent
            and not due
            and not self.pending_terminal_clear
        ):

            self.suppressed += 1
            return "SUPPRESSED"

        state = {
            "status": identity.status,
            "time_s": (
                identity.time_s
                if identity.time_s is not None
                else 0.0
            ),
        }

        if identity.visible:

            state["position"] = identity.position
            state["targets"] = identity.targets

        if not self._send(
            state,
            frame if identity.visible else None,
        ):

            if self.terminal_generation == generation:
                self.pending_terminal_clear = True

            return "FAILED"

        if self.terminal_generation == generation:
            self.pending_terminal_clear = False

        self.last_published = identity
        self.last_publish_time = now

        return "PUBLISHED"

    def get_diagnostics(self):

        identity = self.last_observed

        return {
            "simulation_only": True,
            "closed": self.closed,
            "generation": self.generation,
            "highest_generation": self.highest_generation,
            "terminal_generation": self.terminal_generation,
            "terminal_status": self.terminal_status,
            "pending_terminal_clear": self.pending_terminal_clear,
            "transport_exceptions": self.transport_exceptions,
            "last_transport_error": self.last_transport_error,
            "mission_version": (
                identity.mission_version
                if identity else None
            ),
            "route_activations": (
                identity.route_activations
                if identity else None
            ),
            "attempts": self.attempts,
            "published": self.published,
            "failures": self.failures,
            "suppressed": self.suppressed,
            "stale_rejections": self.stale_rejections,
            "invalid_rejections": self.invalid_rejections,
            "generation_clears": self.generation_clears,
        }

    def close(self):

        if not self.closed:

            self.transmitter.close()
            self.closed = True
