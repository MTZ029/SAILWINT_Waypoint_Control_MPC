
"""SAILWINT wind service for simulation and telemetry."""

import os
import time
import threading
import math
from datetime import datetime, timezone

from api_handler import fetch_with_cache
from wind_api import SOURCE, MAX_AGE, fetch_wind, valid_wind


class WindService:

    def __init__(self):

        # SAILWINT: Select wind source.
        self.mode = os.getenv("SAILWINT_WIND_MODE", "LIVE").upper()

        if self.mode not in ("LIVE", "SIMULATED", "MANUAL"):
            raise ValueError(f"Unknown wind mode: {self.mode}")

        # Manual wind configuration.
        self.manual_speed = float(
            os.getenv("SAILWINT_WIND_SPEED", "6.33")
        )

        self.manual_direction = float(
            os.getenv("SAILWINT_WIND_DIRECTION", "291")
        )

        if self.mode == "MANUAL":
            if not valid_wind({
                "wind_speed_mps": self.manual_speed,
                "wind_direction_deg": self.manual_direction
            }):
                raise ValueError("Invalid manual wind configuration")

        self._start_time = time.monotonic()

        # Original background API infrastructure.
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._sample = None
        self._thread = threading.Thread(
            target=self._run,
            daemon=True
        )

    def start(self):

        self._start_time = time.monotonic()

        print(f"WIND MODE: {self.mode}", flush=True)

        # Only LIVE mode requires an API worker.
        if self.mode == "LIVE":
            self._thread.start()

    def _run(self):

        while not self._stop.is_set():

            try:
                sample = fetch_with_cache(
                    SOURCE,
                    fetch_wind,
                    valid_wind,
                    MAX_AGE
                )

            except Exception as exc:
                print(f"Wind worker error: {exc}", flush=True)
                sample = None

            with self._lock:
                self._sample = sample

            self._stop.wait(60)

    def _simulated_wind(self):

        t = time.monotonic() - self._start_time

        # Direction oscillates around 291 degrees.
        # Amplitude: 60 degrees.
        # Period: 60 seconds.
        direction = (
            291 + 60 * math.sin(2 * math.pi * t / 60)
        ) % 360

        # Speed oscillates around 6.33 m/s.
        # Amplitude: 2 m/s.
        # Period: 40 seconds.
        speed = (
            6.33 + 2 * math.sin(2 * math.pi * t / 40)
        )

        return {
            "wind_speed_mps": speed,
            "wind_direction_deg": direction
        }

    def snapshot(self):

        # SAILWINT: Dynamic simulated wind.
        if self.mode == "SIMULATED":
            return self._simulated_wind(), "SIMULATED"

        # SAILWINT: Fixed manually specified wind.
        if self.mode == "MANUAL":
            return {
                "wind_speed_mps": self.manual_speed,
                "wind_direction_deg": self.manual_direction % 360
            }, "MANUAL"

        # Original LIVE wind implementation.
        with self._lock:
            sample = self._sample

        if not sample or not valid_wind(sample.get("data")):
            return None, "UNAVAILABLE"

        try:

            now = datetime.now(timezone.utc)

            received = datetime.fromisoformat(
                sample["received_at"]
            )

            model = datetime.fromisoformat(
                sample["data"]["model_time_utc"]
            )

            if model.tzinfo is None:
                model = model.replace(tzinfo=timezone.utc)

            age = (now - received).total_seconds()
            model_age = (now - model).total_seconds()

        except (ValueError, TypeError, KeyError):
            return None, "INVALID TIMESTAMP"

        status = (
            f"{sample['origin'].upper()} | "
            f"receipt age {age:.0f}s | "
            f"model age {model_age:.0f}s"
        )

        if (
            sample["stale"]
            or not 0 <= age <= MAX_AGE
            or not -900 <= model_age <= 1800
        ):
            return None, "STALE | " + status

        return sample["data"], status

    def close(self):

        self._stop.set()

        if self._thread.is_alive():
            self._thread.join(timeout=0.2)

    def publish(self, mav):

        data, status = self.snapshot()

        # Publish fresh API data or explicitly selected test data.
        publish_allowed = (
            status.startswith("LIVE |")
            or status in ("SIMULATED", "MANUAL")
        )

        if data is not None and publish_allowed:

            speed = data["wind_speed_mps"]
            angle = math.radians(data["wind_direction_deg"])

            nan = float("nan")

            # Original MAVLink wind-from conversion.
            mav.wind_cov_send(
                int(datetime.now(timezone.utc).timestamp() * 1e6),
                -speed * math.cos(angle),
                -speed * math.sin(angle),
                nan, nan, nan, nan, nan, nan
            )

        print(
            "MODEL WIND | " + status +
            (
                f" | {data['wind_speed_mps']:.2f} m/s "
                f"FROM {data['wind_direction_deg']:.0f} deg"
                if data else ""
            ),
            flush=True
        )
