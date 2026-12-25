from mission_planner import MissionConfig

from mission_comparison import (
    run_comparison,
    print_comparison,
    save_comparison,
    mission_successful
)

from mission_report import generate_report

config = MissionConfig(
    goal=(300.0, 300.0),
    mandatory_waypoints=(
        (100.0, 0.0),
        (100.0, 300.0),
        (300.0, 300.0)
    )
)

comparison = run_comparison(config)

print_comparison(comparison)

for method, result in comparison["results"].items():

    summary = result["summary"]

    assert mission_successful(summary, config)
    assert summary["waypoint_index"] == 3
    assert summary["waypoint_count"] == 3

    print(f"Method {method}: ALL WAYPOINTS REACHED")

for result in comparison["comparisons"].values():
    assert result["comparable"]

directory = save_comparison(
    comparison,
    "data/analysis_tests/multi_waypoint_comparison"
)

report = generate_report(directory)

assert report.is_file()
assert (directory / "waypoint_arrivals.csv").is_file()

print("\nALL MULTI-WAYPOINT ANALYSIS TESTS PASSED")
print("Report:", report)