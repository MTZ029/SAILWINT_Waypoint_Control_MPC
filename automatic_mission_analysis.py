"""SAILWINT automatic post-mission analysis.

Simulation only. Uses recorded MPC mission data.
Never reruns the executed MPC mission.
"""

from predictive_wind_field import get_predicted_wind
import copy
import math
import threading
import traceback
import uuid

from datetime import datetime, timezone
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor

from mission_comparison import (
    run_comparison,
    save_comparison,
    mission_successful
)

from mission_report import generate_report


# ============================================================
# 1. AUTOMATIC MISSION ANALYSIS
# ============================================================

class AutomaticMissionAnalysis:

    def __init__(
        self,
        output_root="data/mission_analysis"
    ):

        self.output_root = Path(output_root)

        self.output_root.mkdir(
            parents=True,
            exist_ok=True
        )

        self._lock = threading.Lock()

        self._jobs = {}

        self._closed = False

        # Serialize report generation.
        self._executor = ThreadPoolExecutor(
            max_workers=1,
            thread_name_prefix="SAILWINT-analysis"
        )

    # ========================================================
    # 2. SUBMIT COMPLETED MISSION
    # ========================================================

    def submit(
        self,
        mission_id,
        config,
        executed_mpc,
        initial_heading,
        disturbed=False,
        reserve=300.0,
        conventional_speed=2.0,
        sample_interval=1.0, wind=get_predicted_wind
    ):

        if not mission_id:
            raise ValueError("Mission ID required")

        if executed_mpc is None:
            raise ValueError("Recorded MPC data required")

        summary = executed_mpc["summary"]

        if not mission_successful(summary, config):

            raise ValueError(
                "Only successful MPC missions "
                "can trigger automatic analysis"
            )

        logger = executed_mpc["logger"]

        if not logger.rows:
            raise ValueError("Empty mission history")

        first = logger.rows[0]
        final = logger.rows[-1]

        if not math.isclose(
            first["time_s"], 0.0, abs_tol=1e-8
        ):
            raise ValueError("Missing initial state")

        if not math.isclose(
            first["energy_wh"], 0.0, abs_tol=1e-8
        ):
            raise ValueError("Invalid initial energy")

        if not math.isclose(
            first["heading_deg"],
            initial_heading % 360.0,
            abs_tol=1e-8
        ):
            raise ValueError("Initial heading mismatch")

        if not all(
            math.isclose(a, b, abs_tol=1e-8)
            for a, b in zip(
                (first["x_m"], first["y_m"]),
                config.start
            )
        ):
            raise ValueError("Initial position mismatch")

        if final["status"] != "SUCCESS":
            raise ValueError("Invalid terminal status")

        if not math.isclose(
            final["energy_wh"],
            summary["total_energy_wh"]
        ):
            raise ValueError("Terminal energy mismatch")

        if not math.isclose(
            final["time_s"],
            summary["duration_s"]
        ):
            raise ValueError("Terminal time mismatch")

        if not math.isclose(
            math.dist(
                (final["x_m"], final["y_m"]),
                config.goal
            ),
            summary["goal_error_m"],
            abs_tol=1e-6
        ):
            raise ValueError("Destination mismatch")

        if not math.isclose(
            logger.sample_interval,
            sample_interval
        ):
            raise ValueError("Sampling interval mismatch")

        with self._lock:

            if self._closed:
                raise RuntimeError("Analysis service closed")

            # Duplicate mission protection.
            if mission_id in self._jobs:
                return self._jobs[mission_id]["future"]

            timestamp = datetime.now(
                timezone.utc
            ).strftime("%Y%m%d_%H%M%S_%fZ")

            directory = self.output_root / (
                f"mission_{timestamp}_"
                f"{uuid.uuid4().hex[:8]}"
            )

            # Preserve mission configuration.
            frozen_config = copy.deepcopy(config)

            # The worker no longer modifies completed
            # mission history. Transfer it by reference.
            future = self._executor.submit(
                self._analyse,
                mission_id,
                directory,
                frozen_config,
                executed_mpc,
                initial_heading,
                disturbed,
                reserve,
                conventional_speed,
                sample_interval, copy.deepcopy(wind)
            )

            self._jobs[mission_id] = {
                "future": future,
                "directory": directory
            }

            return future

    # ========================================================
    # 3. BACKGROUND ANALYSIS
    # ========================================================

    @staticmethod
    def _analyse(
        mission_id,
        directory,
        config,
        executed_mpc,
        initial_heading,
        disturbed,
        reserve,
        conventional_speed,
        sample_interval, wind
    ):

        directory.mkdir(
            parents=True,
            exist_ok=False
        )

        print(
            "\nAUTOMATIC MISSION ANALYSIS STARTED:",
            mission_id
        )

        print("Analysis directory:", directory)

        try:

            # Preserve the executed MPC history first,
            # even if a later baseline or report fails.
            executed_mpc["logger"].save_csv(
                directory / "mission_C.csv"
            )

            comparison = run_comparison(
                config=config,
                initial_heading=initial_heading,
                disturbed=disturbed,
                reserve=reserve,
                conventional_speed=conventional_speed,
                sample_interval=sample_interval,
                executed_mpc=executed_mpc, wind=wind
            )

            if (
                comparison["metadata"]["mpc_source"]
                != "RECORDED_MISSION"
            ):
                raise RuntimeError(
                    "Recorded MPC source not preserved"
                )

            if (
                comparison["results"]["C"]
                is not executed_mpc
            ):
                raise RuntimeError(
                    "Executed MPC result replaced"
                )

            comparison["metadata"]["mission_id"] = (
                str(mission_id)
            )

            save_comparison(
                comparison,
                directory
            )

            report = generate_report(directory)

            result = {
                "status": "SUCCESS",
                "mission_id": mission_id,
                "directory": directory,
                "report": report,
                "comparisons": comparison["comparisons"]
            }

            print(
                "\nAUTOMATIC MISSION ANALYSIS COMPLETED"
            )

            print("PDF report:", report.resolve())

            return result

        except Exception:

            error = traceback.format_exc()

            (directory / "analysis_error.txt").write_text(
                error,
                encoding="utf-8"
            )

            print("\nAUTOMATIC MISSION ANALYSIS FAILED")

            print(error)

            raise

    # ========================================================
    # 4. NON-BLOCKING STATUS INTERFACE
    # ========================================================

    def get_status(self, mission_id):

        with self._lock:

            job = self._jobs.get(mission_id)

        if job is None:
            return "UNKNOWN"

        future = job["future"]

        if future.cancelled():
            return "CANCELLED"

        if future.running():
            return "RUNNING"

        if not future.done():
            return "QUEUED"

        if future.exception() is not None:
            return "FAILED"

        return "SUCCESS"

    def get_directory(self, mission_id):

        with self._lock:

            job = self._jobs.get(mission_id)

            if job is None:
                return None

            return job["directory"]

    # ========================================================
    # 5. SERVICE SHUTDOWN
    # ========================================================

    def close(self, wait=True):

        with self._lock:

            self._closed = True

        self._executor.shutdown(
            wait=wait,
            cancel_futures=False
        )
