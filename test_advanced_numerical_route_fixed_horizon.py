"""Controlled numerical prediction horizon experiment.

Production files remain unchanged.
The actual optimizer and energy acceptance policy are retained.
"""

import os
import json

from pathlib import Path
from copy import deepcopy

import advanced_qgc_adapter as adapter_module

from advanced_vessel_worker import AdvancedVesselWorker

import test_advanced_numerical_route_udp as numerical


ROOT = Path(os.environ["SAILWINT_TEST_EVIDENCE"])

original_worker = adapter_module.AdvancedVesselWorker

worker_configurations = []


class FixedHorizonWorker(AdvancedVesselWorker):

    def __init__(
        self,
        optimization_worker,
        period=0.1,
        **session_settings,
    ):

        original = deepcopy(session_settings)

        if session_settings.get("interval") != 30.0:
            raise RuntimeError("Unexpected optimization interval")

        if session_settings.get("latency") != 15.0:
            raise RuntimeError("Unexpected original latency")

        if session_settings.get("threshold_wh") != 0.05:
            raise RuntimeError("Unexpected acceptance threshold")

        if period != 0.1:
            raise RuntimeError("Unexpected navigation period")

        session_settings["latency"] = 25.0
        session_settings["adaptive_latency"] = False

        worker_configurations.append({
            "original_settings": original,
            "experimental_settings": deepcopy(
                session_settings
            ),
            "navigation_period_s": period,
        })

        (ROOT / "experimental_worker_settings.json").write_text(
            json.dumps(
                worker_configurations,
                indent=2,
            ),
            encoding="utf-8",
        )

        print(
            "CONFIGURATION | "
            "Fixed latency=25s | "
            "Adaptive latency=False | "
            "Threshold=0.05Wh | "
            "Navigation period=0.1s",
            flush=True,
        )

        super().__init__(
            optimization_worker,
            period=period,
            **session_settings,
        )


def main():

    # Runtime-only dependency substitution.
    # No production source file is modified.
    adapter_module.AdvancedVesselWorker = FixedHorizonWorker

    try:

        numerical.run()

        if len(worker_configurations) != 1:

            raise AssertionError(
                "Expected exactly one experimental worker"
            )

    finally:

        adapter_module.AdvancedVesselWorker = original_worker


if __name__ == "__main__":
    main()
