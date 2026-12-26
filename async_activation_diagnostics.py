
import math
import csv
from pathlib import Path

import async_mpc_supervisor as supervisor
from safe_route_switching import signature

original_activate = supervisor.activate
records = []


def diagnostic_activate(active, decision, mission_version, request_id):
    actual = signature(active)
    expected = decision["signature"]

    a, p = actual[0], expected[0]

    row = {
        "request_id": request_id,
        "actual_time": actual[1],
        "expected_time": expected[1],
        "time_delta": actual[1] - expected[1],
        "x_delta": a.x - p.x,
        "y_delta": a.y - p.y,
        "position_error_m": math.hypot(a.x - p.x, a.y - p.y),
        "heading_delta": (a.heading - p.heading + 180) % 360 - 180,
        "u_delta": a.u - p.u,
        "v_delta": a.v - p.v,
        "r_delta": a.r - p.r,
        "energy_delta_wh": actual[2] - expected[2],
        "legs_match": actual[3] == expected[3],
        "index_match": actual[4] == expected[4],
        "arrivals_match": actual[5] == expected[5],
        "status_match": actual[6] == expected[6],
        "guidance_match": actual[7] == expected[7],
        "exact_signature": actual == expected,
        "version_match": decision["mission_version"] == mission_version,
        "request_match": decision["request_id"] == request_id,
    }

    names = (
        "filtered_slip",
        "heading_reference",
        "next_update",
        "integral",
    )

    for i, name in enumerate(names):
        av = None if actual[7] is None else actual[7][i]
        pv = None if expected[7] is None else expected[7][i]

        row[name + "_actual"] = av
        row[name + "_predicted"] = pv
        row[name + "_delta"] = (
            av - pv if av is not None and pv is not None else None
        )

    accepted = original_activate(
        active, decision, mission_version, request_id
    )

    row["accepted"] = accepted
    records.append(row)

    print("ACTIVATION DIAGNOSTIC:", row, flush=True)

    return accepted


if __name__ == "__main__":
    from async_spatial_regression import run

    supervisor.activate = diagnostic_activate

    try:
        run("stationary_field", 15.0)
    finally:
        supervisor.activate = original_activate

        output = Path("data/async_state_diagnostics")
        output.mkdir(parents=True, exist_ok=True)

        if records:
            with (output / "activation_diagnostics.csv").open(
                "w", newline="", encoding="utf-8"
            ) as f:
                writer = csv.DictWriter(f, fieldnames=list(records[0]))
                writer.writeheader()
                writer.writerows(records)

        print("ACTIVATION DIAGNOSTICS COMPLETE")
