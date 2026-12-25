
"""Integration test for automatic post-mission analysis."""

import json
import math
import time
import uuid

from pathlib import Path

import pandas as pd

from mission_planner import MissionConfig
from incremental_vessel_controller import (
    IncrementalVesselController
)
from vessel_worker import VesselWorker
from automatic_mission_analysis import (
    AutomaticMissionAnalysis
)


def run_tests():

    print("SAILWINT AUTOMATIC ANALYSIS TEST")
    print("=" * 65)

    config = MissionConfig(
        goal=(0.0, 100.0)
    )

    initial_heading = 270.0
    reserve = 300.0
    disturbed = False
    sample_interval = 1.0

    controller = IncrementalVesselController(
        config=config,
        reserve=reserve,
        disturbed=disturbed
    )

    controller.heading = initial_heading

    worker = VesselWorker(
        controller,
        simulation_rate=1000.0,
        record_mission=True,
        sample_interval=sample_interval
    )

    service = AutomaticMissionAnalysis(
        output_root=(
            "data/analysis_tests/automatic_analysis"
        )
    )

    mission_id = uuid.uuid4().hex

    try:

        # ----------------------------------------------------
        # Execute and record MPC mission.
        # ----------------------------------------------------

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
            raise RuntimeError("Mission timed out")

        assert state["status"] == "SUCCESS", state

        assert worker.get_recording_error() is None

        recorded = worker.get_completed_mission()

        assert recorded is not None

        original_energy = recorded["summary"][
            "total_energy_wh"
        ]

        original_samples = len(
            recorded["logger"].rows
        )

        print("Recorded MPC mission: PASSED")

        # ----------------------------------------------------
        # Submit background analysis.
        # ----------------------------------------------------

        arguments = {
            "mission_id": mission_id,
            "config": config,
            "executed_mpc": recorded,
            "initial_heading": initial_heading,
            "disturbed": disturbed,
            "reserve": reserve,
            "sample_interval": sample_interval
        }

        future = service.submit(**arguments)

        print("Background submission: PASSED")

        # Submit the same mission twice.
        duplicate = service.submit(**arguments)

        assert duplicate is future

        print("Duplicate prevention: PASSED")

        # The worker can be closed after transferring
        # its completed mission history.
        assert worker.close(timeout=5.0)

        print("Independent worker shutdown: PASSED")

        # ----------------------------------------------------
        # Check background progress.
        # ----------------------------------------------------

        timeout = time.monotonic() + 180.0

        previous_status = None

        while not future.done():

            if time.monotonic() >= timeout:
                raise RuntimeError("Analysis timed out")

            status = service.get_status(mission_id)

            if status != previous_status:

                print("Analysis status:", status)

                previous_status = status

            time.sleep(0.1)

        result = future.result()

        assert result["status"] == "SUCCESS"

        assert service.get_status(
            mission_id
        ) == "SUCCESS"

        print("Background completion: PASSED")

        directory = Path(result["directory"])

        # ----------------------------------------------------
        # Validate generated files.
        # ----------------------------------------------------

        expected_files = (
            "mission_A.csv",
            "mission_B.csv",
            "mission_C.csv",
            "mission_summary.csv",
            "energy_comparison.csv",
            "mission_metadata.json",
            "mission_report.pdf"
        )

        for name in expected_files:

            path = directory / name

            assert path.is_file(), name

            assert path.stat().st_size > 0, name

        assert len(
            list((directory / "graphs").glob("*.png"))
        ) == 8

        print("Complete output generation: PASSED")

        # ----------------------------------------------------
        # Validate recorded MPC preservation.
        # ----------------------------------------------------

        metadata = json.loads(
            (directory / "mission_metadata.json")
            .read_text(encoding="utf-8")
        )

        assert metadata["simulation_only"] is True

        assert (
            metadata["mpc_source"]
            == "RECORDED_MISSION"
        )

        assert metadata["mission_id"] == mission_id

        print("Recorded mission metadata: PASSED")

        summary = pd.read_csv(
            directory / "mission_summary.csv"
        ).set_index("strategy")

        assert math.isclose(
            summary.loc["C", "total_energy_wh"],
            original_energy,
            rel_tol=1e-12
        )

        history = pd.read_csv(
            directory / "mission_C.csv"
        )

        assert len(history) == original_samples

        assert math.isclose(
            history.iloc[-1]["energy_wh"],
            original_energy,
            rel_tol=1e-12
        )

        print("Original MPC energy preserved: PASSED")

        print("Original MPC history preserved: PASSED")

        # ----------------------------------------------------
        # Reject unsuccessful missions.
        # ----------------------------------------------------

        failed = dict(recorded)

        failed["summary"] = dict(
            recorded["summary"],
            status="FAILED"
        )

        try:

            service.submit(
                mission_id=uuid.uuid4().hex,
                config=config,
                executed_mpc=failed,
                initial_heading=initial_heading
            )

        except ValueError:

            print("Failed mission rejection: PASSED")

        else:

            raise AssertionError(
                "Failed mission was accepted"
            )

        # ----------------------------------------------------
        # Print final results.
        # ----------------------------------------------------

        print("\nFINAL ENERGY COMPARISON")

        print(
            summary[
                [
                    "status",
                    "total_energy_wh",
                    "duration_min",
                    "final_soc_percent"
                ]
            ].to_string()
        )

        print("\nOUTPUT DIRECTORY:")

        print(directory.resolve())

        print("\nPDF REPORT:")

        print(result["report"].resolve())

    finally:

        worker.close(timeout=5.0)

        service.close(wait=True)

    print("\nAnalysis service shutdown: PASSED")

    print("\nALL AUTOMATIC ANALYSIS TESTS PASSED")


if __name__ == "__main__":

    run_tests()
