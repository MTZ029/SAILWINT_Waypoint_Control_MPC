
"""Validate engineering recording in the asynchronous vessel worker."""

import math
import time
from pathlib import Path

from mission_planner import MissionConfig
from incremental_vessel_controller import (
    IncrementalVesselController
)
from vessel_worker import VesselWorker


def run_tests():

    print("SAILWINT WORKER RECORDING TEST")
    print("=" * 60)

    config = MissionConfig(
        goal=(0.0, 100.0)
    )

    controller = IncrementalVesselController(
        config
    )

    controller.heading = 270.0

    worker = VesselWorker(
        controller,
        simulation_rate=1000.0,
        record_mission=True,
        sample_interval=1.0
    )

    try:

        worker.command("start_mission")

        timeout = time.monotonic() + 120.0

        while time.monotonic() < timeout:

            state = worker.get_state()

            if state["status"] in (
                "SUCCESS",
                "FAILED",
                "ABORTED"
            ):
                break

            time.sleep(0.01)

        else:

            raise RuntimeError(
                "Mission test timed out"
            )

        assert state["status"] == "SUCCESS", state

        print("Mission completion: PASSED")

        assert worker.get_recording_error() is None

        result = worker.get_completed_mission()

        assert result is not None

        print("Completed mission retrieval: PASSED")

        logger = result["logger"]

        summary = result["summary"]

        final = result["final_state"]

        first_row = logger.rows[0]

        final_row = logger.rows[-1]

        assert first_row["time_s"] == 0.0

        assert first_row["energy_wh"] == 0.0

        assert first_row["soc_percent"] == 100.0

        assert first_row["heading_deg"] == 270.0

        assert first_row["x_m"] == config.start[0]

        assert first_row["y_m"] == config.start[1]

        print("Initial state consistency: PASSED")

        assert final_row["status"] == "SUCCESS"

        assert math.isclose(
            final_row["time_s"],
            final["time_s"]
        )

        assert math.isclose(
            final_row["energy_wh"],
            final["energy_wh"]
        )

        assert math.isclose(
            final["energy_wh"],
            state["energy_wh"]
        )

        print("Terminal state consistency: PASSED")

        assert all(
            b["time_s"] >= a["time_s"]
            for a, b in zip(
                logger.rows,
                logger.rows[1:]
            )
        )

        print("Simulation time consistency: PASSED")

        assert math.isclose(
            summary["total_energy_wh"],
            summary["propulsion_energy_wh"]
            + summary["auxiliary_energy_wh"]
        )

        print("Energy balance: PASSED")

        assert math.isclose(
            summary["peak_power_w"],
            state["peak_electrical_power_w"]
        )

        print("Peak power consistency: PASSED")

        assert all(
            row["wind_speed_mps"] is not None
            and row["wind_direction_deg"] is not None
            for row in logger.rows
        )

        print("Wind data completeness: PASSED")

        count = len(logger.rows)

        time.sleep(0.1)

        assert len(logger.rows) == count

        assert (
            worker.get_completed_mission()
            is result
        )

        print("Completed history preservation: PASSED")

        path = logger.save_csv(
            Path("data/analysis_tests")
            / "worker_recorded_mission.csv"
        )

        assert path.is_file()

        print("Engineering CSV export: PASSED")

        print("\nMISSION RESULTS")

        for key, value in summary.items():
            print(f"{key}: {value}")

        print("\nCSV:", path)

    finally:

        assert worker.close(timeout=5.0)

    print("\nWorker shutdown: PASSED")

    print("\nALL WORKER RECORDING TESTS PASSED")


if __name__ == "__main__":
    run_tests()
    