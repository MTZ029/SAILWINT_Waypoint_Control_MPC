"""Transactional MAVLink mission receiver for simulation-only advanced MPC."""

import math
import time

from advanced_qgc_mission_bridge import convert_upload


class AdvancedMissionReceiver:

    def __init__(
        self,
        connection,
        coordinator,
        settings,
        constants,
        *,
        clock=time.monotonic,
        upload_timeout=5.0,
        request_retry_interval=0.5,
        maximum_request_retries=5,
        ack_replay_window=5.0,
        maximum_items=500,
        system_id=42,
        component_id=1,
    ):
        self.connection = connection
        self.coordinator = coordinator
        self.settings = settings
        self.M = constants
        self.clock = clock

        if isinstance(upload_timeout, bool):
            raise ValueError("Invalid upload timeout")

        self.upload_timeout = float(upload_timeout)

        if isinstance(request_retry_interval, bool):
            raise ValueError("Invalid request retry interval")

        self.request_retry_interval = float(request_retry_interval)

        if (
            not math.isfinite(self.request_retry_interval)
            or self.request_retry_interval <= 0
        ):
            raise ValueError("Invalid request retry interval")

        if (
            type(maximum_request_retries) is not int
            or maximum_request_retries < 0
        ):
            raise ValueError("Invalid maximum request retries")

        self.maximum_request_retries = maximum_request_retries

        if isinstance(ack_replay_window, bool):
            raise ValueError("Invalid ACK replay window")

        self.ack_replay_window = float(ack_replay_window)

        if (
            not math.isfinite(self.ack_replay_window)
            or self.ack_replay_window <= 0
        ):
            raise ValueError("Invalid ACK replay window")

        if not math.isfinite(self.upload_timeout) or self.upload_timeout <= 0:
            raise ValueError("Invalid upload timeout")

        if type(maximum_items) is not int or maximum_items < 2:
            raise ValueError("Invalid maximum mission size")

        self.maximum_items = maximum_items
        self.system_id = system_id
        self.component_id = component_id

        self.items = []
        self.waypoints = []
        self.pending = []
        self.expected_count = 0
        self.upload_source = None
        self.receiving = False
        self.last_activity = None
        self.last_error = None

        self.last_request = None
        self.request_retries = 0

        self._ack_replay = None

        self.total_request_retries = 0
        self.total_ack_replays = 0
        self.retry_exhaustions = 0
        self.total_upload_expirations = 0

    def _ack(self, source, result, mission_type=0):
        self.connection.mav.mission_ack_send(
            source[0], source[1], result, mission_type
        )


    def _request(self):
        self.connection.mav.mission_request_int_send(
            self.upload_source[0],
            self.upload_source[1],
            len(self.pending),
            0,
        )

        self.last_request = self.clock()

    def _retry_request(self, *, immediate=False):
        if not self.receiving:
            return False

        if self.request_retries >= self.maximum_request_retries:
            return False

        if (
            not immediate
            and self.last_request is not None
            and self.clock() - self.last_request
                < self.request_retry_interval
        ):
            return False

        self._request()
        self.request_retries += 1
        self.total_request_retries += 1

        return True

    @staticmethod
    def _item_signature(item):
        """Compare payload fields, including independently decoded NaNs."""

        def normalize(value):
            if isinstance(value, float) and math.isnan(value):
                return ("MAVLINK_NAN",)
            return value

        return tuple(
            normalize(getattr(item, field))
            for field in (
                "target_system",
                "target_component",
                "seq",
                "frame",
                "command",
                "current",
                "autocontinue",
                "param1",
                "param2",
                "param3",
                "param4",
                "x",
                "y",
                "z",
            )
        ) + (getattr(item, "mission_type", 0),)

    def _expire_ack_replay(self):
        if (
            self._ack_replay is not None
            and self.clock() >= self._ack_replay[2]
        ):
            self._ack_replay = None

    def _replay_final_ack(self, source, item):
        self._expire_ack_replay()

        if self._ack_replay is None:
            return False

        cached_source, signature, expiry = self._ack_replay

        if source != cached_source:
            return False

        if self._item_signature(item) != signature:
            return False

        self._ack(source, self.M.MAV_MISSION_ACCEPTED)
        self.total_ack_replays += 1

        return True

    def get_recovery_diagnostics(self):
        self._expire_ack_replay()

        return {
            "request_retries": self.request_retries,
            "total_request_retries": self.total_request_retries,
            "total_ack_replays": self.total_ack_replays,
            "retry_exhaustions": self.retry_exhaustions,
            "total_upload_expirations": self.total_upload_expirations,
            "ack_replay_available": self._ack_replay is not None,
        }


    def _reset(self):
        self.pending = []
        self.expected_count = 0
        self.upload_source = None
        self.receiving = False
        self.last_activity = None
        self.last_request = None
        self.request_retries = 0

    def _reject(self, source, result, reason):
        self.last_error = str(reason)
        self._reset()
        self._ack(source, result)


    def tick(self):
        """Service retries and cancel expired incomplete uploads."""
        self._expire_ack_replay()

        if not self.receiving:
            return False

        now = self.clock()

        if now - self.last_activity >= self.upload_timeout:
            self.total_upload_expirations += 1
            self._reject(
                self.upload_source,
                self.M.MAV_MISSION_OPERATION_CANCELLED,
                "Mission upload timed out",
            )
            return True

        if (
            self.last_request is not None
            and now - self.last_request >= self.request_retry_interval
        ):
            if self.request_retries >= self.maximum_request_retries:
                self.retry_exhaustions += 1
                self.total_upload_expirations += 1

                self._reject(
                    self.upload_source,
                    self.M.MAV_MISSION_OPERATION_CANCELLED,
                    "Mission request retry budget exhausted",
                )

                return True

            self._retry_request()

        return False

    def _clear(self, source):
        try:
            self.coordinator.clear()

        except (ValueError, RuntimeError, TypeError) as exc:
            self._reject(
                source,
                self.M.MAV_MISSION_DENIED,
                exc,
            )
            return

        self.items = []
        self.waypoints = []
        self.last_error = None
        self._ack_replay = None
        self._reset()
        self._ack(source, self.M.MAV_MISSION_ACCEPTED)

    def _validate_item(self, item):
        if item.command != self.M.MAV_CMD_NAV_WAYPOINT:
            return self.M.MAV_MISSION_UNSUPPORTED

        if item.frame not in (0, 3, 5, 6, 10, 11):
            return self.M.MAV_MISSION_UNSUPPORTED_FRAME

        if not -900000000 <= item.x <= 900000000:
            return self.M.MAV_MISSION_INVALID_PARAM5_X

        if not -1800000000 <= item.y <= 1800000000:
            return self.M.MAV_MISSION_INVALID_PARAM6_Y

        if not math.isfinite(item.z):
            return self.M.MAV_MISSION_INVALID_PARAM7

        return None

    def _complete(self, source):
        points = [
            (item.x / 1e7, item.y / 1e7)
            for item in self.pending
        ]

        try:
            upload = convert_upload(
                points,
                **self.settings(),
            )

        except (ValueError, TypeError) as exc:
            self._reject(
                source,
                self.M.MAV_MISSION_INVALID,
                exc,
            )
            return

        try:
            self.coordinator.replace(upload)

        except (ValueError, RuntimeError, TypeError) as exc:
            self._reject(
                source,
                self.M.MAV_MISSION_DENIED,
                exc,
            )
            return

        # Commit only after coordinator acceptance.
        self.items = list(self.pending)
        self.waypoints = points
        self.last_error = None

        self._ack_replay = (
            source,
            self._item_signature(self.pending[-1]),
            self.clock() + self.ack_replay_window,
        )

        self._reset()

        self._ack(
            source,
            self.M.MAV_MISSION_ACCEPTED,
        )

    def handle_message(self, message):
        kind = message.get_type()

        if not kind.startswith("MISSION_"):
            return False

        if getattr(message, "target_system", self.system_id) not in (
            0, self.system_id
        ):
            return False

        if getattr(message, "target_component", self.component_id) not in (
            0, self.component_id
        ):
            return False

        self.tick()

        source = (
            message.get_srcSystem(),
            message.get_srcComponent(),
        )

        mission_type = getattr(message, "mission_type", 0)

        if mission_type in (1, 2):

            if kind == "MISSION_COUNT":
                result = (
                    self.M.MAV_MISSION_ACCEPTED
                    if message.count == 0
                    else self.M.MAV_MISSION_UNSUPPORTED
                )
                self._ack(source, result, mission_type)

            elif kind == "MISSION_REQUEST_LIST":
                self.connection.mav.mission_count_send(
                    source[0], source[1], 0, mission_type
                )

            elif kind == "MISSION_CLEAR_ALL":
                self._ack(
                    source,
                    self.M.MAV_MISSION_ACCEPTED,
                    mission_type,
                )

            return True

        if mission_type != 0:
            return False

        if kind in (
            "MISSION_COUNT",
            "MISSION_CLEAR_ALL",
            "MISSION_ITEM_INT",
        ):
            if self.receiving and source != self.upload_source:

                if kind != "MISSION_ITEM_INT":
                    self._ack(
                        source,
                        self.M.MAV_MISSION_DENIED,
                    )

                return True

        if kind == "MISSION_COUNT":

            if not self.receiving:
                self._ack_replay = None

            if message.count == 0:
                self._clear(source)
                return True

            if message.count > self.maximum_items:
                self._reject(
                    source,
                    self.M.MAV_MISSION_NO_SPACE,
                    "Mission exceeds maximum size",
                )
                return True

            if message.count < 2:
                self._reject(
                    source,
                    self.M.MAV_MISSION_INVALID,
                    "Home and at least one waypoint required",
                )
                return True

            if self.receiving:
                if message.count == self.expected_count:
                    self._retry_request(immediate=True)
                    return True

                self._ack(
                    source,
                    self.M.MAV_MISSION_DENIED,
                )
                return True

            self._ack_replay = None
            self.request_retries = 0
            self.last_request = None

            self.pending = []
            self.expected_count = message.count
            self.upload_source = source
            self.receiving = True
            self.last_activity = self.clock()
            self.last_error = None

            self._request()

        elif kind == "MISSION_ITEM_INT":

            if not self.receiving:
                self._replay_final_ack(source, message)
                return True

            if message.seq != len(self.pending):
                self._retry_request(immediate=True)
                return True

            error = self._validate_item(message)

            if error is not None:
                self._reject(
                    source,
                    error,
                    "Invalid mission item",
                )
                return True

            self.pending.append(message)
            self.last_activity = self.clock()
            self.request_retries = 0
            self.last_request = None

            if len(self.pending) < self.expected_count:
                self._request()
            else:
                self._complete(source)

        elif kind == "MISSION_CLEAR_ALL":
            self._clear(source)

        elif kind == "MISSION_REQUEST_LIST":
            self.connection.mav.mission_count_send(
                source[0],
                source[1],
                len(self.items),
                0,
            )

        elif kind == "MISSION_REQUEST_INT":

            if not 0 <= message.seq < len(self.items):
                self._ack(
                    source,
                    self.M.MAV_MISSION_INVALID_SEQUENCE,
                )
                return True

            item = self.items[message.seq]

            self.connection.mav.mission_item_int_send(
                source[0],
                source[1],
                item.seq,
                item.frame,
                item.command,
                item.current,
                item.autocontinue,
                item.param1,
                item.param2,
                item.param3,
                item.param4,
                item.x,
                item.y,
                item.z,
                0,
            )

        else:
            return False

        return True
