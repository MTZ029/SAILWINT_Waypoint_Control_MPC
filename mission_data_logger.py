
"""SAILWINT simulation-only engineering mission logger."""

import csv
import json
import math
from pathlib import Path


TERMINAL_STATES = (
    "SUCCESS",
    "FAILED",
    "ABORTED"
)


class MissionDataLogger:

    FIELDS = (
        "time_s",
        "status",
        "x_m",
        "y_m",
        "heading_deg",
        "speed_mps",
        "reference_speed_mps",
        "thrust_n",
        "rudder_deg",
        "electrical_power_w",
        "peak_electrical_power_w",
        "energy_wh",
        "soc_percent",
        "distance_m",
        "goal_error_m",
        "wind_speed_mps",
        "wind_direction_deg",
        "mpc_solves",
        "reserve_released",
        "waypoint_index", "waypoint_count", "reached_waypoints_json"
    )

    def __init__(self, sample_interval=1.0):

        if (
            not math.isfinite(sample_interval)
            or sample_interval <= 0
        ):
            raise ValueError("Invalid sample interval")

        self.sample_interval = sample_interval
        self.rows = []

    def record(self, state, wind=None, force=False):

        time_s = state["time_s"]
        status = state["status"]

        if not math.isfinite(time_s) or time_s < 0:
            raise ValueError("Invalid simulation time")

        if self.rows:

            previous = self.rows[-1]

            elapsed = time_s - previous["time_s"]

            if elapsed < -1e-8:
                raise ValueError("Simulation time reversed")

            status_changed = (
                status != previous["status"]
            )

            replanned = (
                state["solves"]
                != previous["mpc_solves"]
            )

            if (
                elapsed < self.sample_interval - 1e-8
                and not status_changed
                and not replanned
                and state.get("waypoint_index", 0) == previous.get("waypoint_index", 0)
                and not force
            ):
                return False

        x, y = state["position"]

        wind = wind or {}

        row = {
            "time_s": time_s,
            "status": status,
            "x_m": x,
            "y_m": y,
            "heading_deg": state["heading"],
            "speed_mps": state["velocity"],
            "reference_speed_mps": state["reference_speed"],
            "thrust_n": state["thrust"],
            "rudder_deg": state["rudder"],
            "electrical_power_w": state["electrical_power_w"],
            "peak_electrical_power_w":
                state["peak_electrical_power_w"],
            "energy_wh": state["energy_wh"],
            "soc_percent": state["soc"],
            "distance_m": state["distance_m"],
            "goal_error_m": state["goal_error_m"],
            "wind_speed_mps": wind.get("wind_speed_mps"),
            "wind_direction_deg":
                wind.get("wind_direction_deg"),
            "mpc_solves": state["solves"],
            "reserve_released": state["reserve_released"],
            "waypoint_index": state.get("waypoint_index", 0),
            "waypoint_count": state.get("waypoint_count", 0),
            "reached_waypoints_json": json.dumps(state.get("reached_waypoints", ()), allow_nan=False)
        }

        if self.rows and row == self.rows[-1]:
            return False

        self.rows.append(row)

        return True

    def save_csv(self, filename):

        if not self.rows:
            raise RuntimeError("No mission data recorded")

        path = Path(filename)

        path.parent.mkdir(
            parents=True,
            exist_ok=True
        )

        with path.open(
            "w",
            newline="",
            encoding="utf-8"
        ) as file:

            writer = csv.DictWriter(
                file,
                fieldnames=self.FIELDS
            )

            writer.writeheader()
            writer.writerows(self.rows)

        return path

    def summary(self, auxiliary_power=15.0):

        if not self.rows:
            raise RuntimeError("No mission data recorded")

        if (
            not math.isfinite(auxiliary_power)
            or auxiliary_power < 0
        ):
            raise ValueError("Invalid auxiliary power")

        first = self.rows[0]
        final = self.rows[-1]

        if (
            abs(first["time_s"]) > 1e-8
            or abs(first["energy_wh"]) > 1e-8
        ):
            raise RuntimeError(
                "Complete mission history required"
            )

        duration = final["time_s"]
        energy = final["energy_wh"]
        distance_km = final["distance_m"] / 1000.0

        auxiliary_energy = (
            auxiliary_power * duration / 3600.0
        )

        propulsion_energy = energy - auxiliary_energy

        if propulsion_energy < -1e-8:
            raise ValueError(
                "Energy and auxiliary power inconsistent"
            )

        return {
            "status": final["status"],
            "duration_s": duration,
            "duration_min": duration / 60.0,
            "distance_km": distance_km,
            "total_energy_wh": energy,
            "auxiliary_energy_wh": auxiliary_energy,
            "propulsion_energy_wh":
                max(0.0, propulsion_energy),
            "average_power_w":
                energy * 3600.0 / duration
                if duration > 0 else None,
            "peak_power_w":
                final["peak_electrical_power_w"],
            "energy_per_km":
                energy / distance_km
                if distance_km > 0 else None,
            "final_soc_percent":
                final["soc_percent"],
            "goal_error_m":
                final["goal_error_m"],
            "mpc_solves":
                final["mpc_solves"],
            "reserve_released":
                final["reserve_released"],
            "samples": len(self.rows),
            "waypoint_index": final["waypoint_index"],
            "waypoint_count": final["waypoint_count"],
            "reached_waypoints_json": final["reached_waypoints_json"]
        }

