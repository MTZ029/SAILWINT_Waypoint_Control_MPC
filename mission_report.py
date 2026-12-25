"""SAILWINT automatic mission performance PDF report.

Simulation only. Not intended for physical vessel navigation.
"""

import math
import json
import textwrap
from datetime import datetime, timezone
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import pandas as pd

from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle

from mission_visualizer import (
    load_mission_data,
    generate_all_graphs
)


# ============================================================
# 1. REPORT CONFIGURATION
# ============================================================

NAVY = "#102D40"
CYAN = "#0891B2"
LIGHT = "#EAF3F7"
GRAY = "#64748B"
DARK = "#172B3A"
WHITE = "#FFFFFF"

PAGE_SIZE = (8.27, 11.69)
TOTAL_PAGES = 9

METHODS = ("A", "B", "C")

LABELS = {
    "A": "Conventional",
    "B": "Optimized direct",
    "C": "Predictive MPC"
}

GRAPH_FILES = (
    "01_vessel_trajectories.png",
    "02_cumulative_energy.png",
    "03_electrical_power.png",
    "04_battery_soc.png",
    "05_velocity_tracking.png",
    "06_wind_exposure.png",
    "07_energy_breakdown.png",
    "08_performance_comparison.png"
)


# ============================================================
# 2. FORMATTING UTILITIES
# ============================================================

def number(value, decimals=2):

    try:
        value = float(value)

        if not math.isfinite(value):
            return "N/A"

        return f"{value:,.{decimals}f}"

    except (TypeError, ValueError):
        return "N/A"


def boolean(value):

    return str(value).strip().lower() in (
        "true", "1", "yes"
    )


def get_comparison(data, reference, candidate):

    comparisons = data["comparisons"]

    rows = comparisons[
        (comparisons["reference_method"] == reference)
        &
        (comparisons["candidate_method"] == candidate)
    ]

    if len(rows) != 1:
        raise ValueError(
            f"Missing or duplicate comparison: "
            f"{reference} vs {candidate}"
        )

    row = rows.iloc[0]

    if not boolean(row["comparable"]):
        return None

    return row


def saving_text(comparison):

    if comparison is None:
        return "N/A"

    value = comparison["energy_saving_percent"]

    if pd.isna(value):
        return "N/A"

    return f"{number(value)}%"


def paragraph(fig, text, x, y,
              width=88, fontsize=10,
              color=DARK):

    wrapped = textwrap.fill(
        str(text),
        width=width
    )

    fig.text(
        x, y,
        wrapped,
        fontsize=fontsize,
        color=color,
        va="top",
        linespacing=1.5
    )


# ============================================================
# 3. COMMON PAGE DESIGN
# ============================================================

def new_page(title, page_number):

    fig = plt.figure(
        figsize=PAGE_SIZE,
        facecolor=WHITE
    )

    fig.add_artist(
        Rectangle(
            (0, 0.90),
            1, 0.10,
            transform=fig.transFigure,
            facecolor=NAVY,
            edgecolor="none"
        )
    )

    fig.text(
        0.065, 0.967,
        "SAILWINT / ENGINEERING ANALYSIS",
        fontsize=9,
        color="#8DE5F2",
        fontweight="bold"
    )

    fig.text(
        0.065, 0.925,
        title,
        fontsize=20,
        color=WHITE,
        fontweight="bold"
    )

    fig.add_artist(
        Rectangle(
            (0.065, 0.047),
            0.87, 0.0015,
            transform=fig.transFigure,
            facecolor=CYAN,
            edgecolor="none"
        )
    )

    fig.text(
        0.065, 0.028,
        "NUMERICAL SIMULATION ONLY",
        fontsize=7.5,
        color=GRAY
    )

    fig.text(
        0.935, 0.028,
        f"{page_number} / {TOTAL_PAGES}",
        fontsize=8,
        color=GRAY,
        ha="right"
    )

    return fig


def save_page(pdf, fig):

    try:
        pdf.savefig(fig)
    finally:
        plt.close(fig)


def section_heading(fig, text, y):

    fig.text(
        0.065, y,
        text,
        fontsize=13,
        fontweight="bold",
        color=CYAN
    )


def metric_card(fig, x, y, width,
                height, label, value, subtitle):

    fig.add_artist(
        Rectangle(
            (x, y),
            width, height,
            transform=fig.transFigure,
            facecolor=LIGHT,
            edgecolor="#D5E4EB",
            linewidth=0.8
        )
    )

    fig.text(
        x + 0.018,
        y + height - 0.025,
        label,
        fontsize=9,
        color=GRAY
    )

    fig.text(
        x + 0.018,
        y + height * 0.40,
        value,
        fontsize=25,
        fontweight="bold",
        color=NAVY
    )

    fig.text(
        x + 0.018,
        y + 0.014,
        subtitle,
        fontsize=8,
        color=GRAY
    )


# ============================================================
# 4. PAGE 1: EXECUTIVE SUMMARY
# ============================================================

def page_executive_summary(pdf, data):

    fig = new_page(
        "Mission Performance Report", 1
    )

    summary = data["summary"]
    metadata = data["metadata"]
    config = metadata["mission_config"]

    mpc = summary.loc["C"]

    ac = get_comparison(
        data, "CONVENTIONAL", "MPC"
    )

    bc = get_comparison(
        data, "OPTIMIZED_DIRECT", "MPC"
    )

    points = [config["start"]] + list(config.get("mandatory_waypoints") or [config["goal"]])
    distance = sum(math.dist(a, b) for a, b in zip(points, points[1:])) / 1000

    fig.text(
        0.065, 0.855,
        "Energy-aware autonomous navigation",
        fontsize=16,
        color=DARK,
        fontweight="bold"
    )

    paragraph(
        fig,
        "Comparative evaluation of conventional navigation, "
        "speed-optimized direct navigation and predictive "
        "model-based route optimization.",
        0.065, 0.825
    )

    metric_card(
        fig, 0.065, 0.625, 0.42, 0.125,
        "Energy saving",
        saving_text(ac),
        "MPC vs conventional"
    )

    metric_card(
        fig, 0.515, 0.625, 0.42, 0.125,
        "Additional energy saving",
        saving_text(bc),
        "MPC vs optimized direct"
    )

    metric_card(
        fig, 0.065, 0.475, 0.42, 0.125,
        "Final battery SOC",
        f'{number(mpc["final_soc_percent"])}%',
        "Recorded MPC terminal state"
    )

    metric_card(
        fig, 0.515, 0.475, 0.42, 0.125,
        "Mission duration",
        f'{number(mpc["duration_min"])} min',
        "Executed MPC simulation"
    )

    section_heading(fig, "Mission overview", 0.425)

    overview = (
        f"Mandatory route distance: {distance:.3f} km\n"
        f"Mission deadline: "
        f'{config["deadline"] / 60:.2f} min\n'
        f'MPC status: {mpc["status"]}\n'
        f'MPC data source: {metadata["mpc_source"]}\n'
        f'MPC energy: {number(mpc["total_energy_wh"])} Wh\n'
        f'Arrival error: {number(mpc["goal_error_m"], 3)} m'
    )

    fig.text(
        0.065, 0.395,
        overview,
        fontsize=11,
        color=DARK,
        va="top",
        linespacing=1.7
    )

    section_heading(fig, "Interpretation", 0.225)

    paragraph(
        fig,
        "Energy savings are reported only for comparable "
        "completed missions. Lower energy consumption may "
        "require additional travel time or distance. "
        "The results apply to the configured numerical "
        "simulation and are not physical vessel measurements.",
        0.065, 0.195
    )

    fig.text(
        0.065, 0.085,
        "Generated: " +
        datetime.now(timezone.utc).strftime(
            "%Y-%m-%d %H:%M UTC"
        ),
        fontsize=8,
        color=GRAY
    )

    save_page(pdf, fig)


# ============================================================
# 5. PAGE 2: CONFIGURATION AND ASSUMPTIONS
# ============================================================

def page_configuration(pdf, data):

    fig = new_page(
        "Mission Configuration", 2
    )

    metadata = data["metadata"]
    config = metadata["mission_config"]

    rows = [
        ("Start position (east, north)",
         f'{tuple(config["start"])} m'),

        ("Destination (east, north)",
         f'{tuple(config["goal"])} m'),

        ("Mission deadline",
         f'{number(config["deadline"])} s'),

        ("Battery capacity",
         f'{number(config["battery_capacity"])} Wh'),

        ("Maximum motor thrust",
         f'{number(config["max_thrust"])} N'),

        ("Combined propulsion efficiency",
         f'{number(100 * config["efficiency"], 4)}%'),

        ("Auxiliary electrical power",
         f'{number(config["auxiliary_power"])} W'),

        ("Waypoint grid spacing",
         f'{number(config["grid_step"])} m'),

        ("Wind samples per segment",
         str(config["samples"])),

        ("Initial vessel heading",
         f'{number(metadata["initial_heading_deg"])} deg'),

        ("Planning reserve",
         f'{number(metadata["planning_reserve_s"])} s'),

        ("Conventional reference speed",
         f'{number(metadata["conventional_speed_mps"])} m/s'),

        ("Engineering sampling interval",
         f'{number(metadata["sample_interval_s"])} s'),

        ("Disturbance enabled",
         str(metadata["disturbed"])),

        ("MPC data source",
         str(metadata["mpc_source"])),
        ("Weather mode", metadata.get("weather", {}).get("mode", "SIMULATED")),
        ("Forecast mission start (UTC)", datetime.fromtimestamp(metadata["weather"]["mission_start_timestamp"], timezone.utc).strftime("%Y-%m-%d %H:%M:%S") if metadata.get("weather", {}).get("mode") == "LIVE" else "N/A")
    ]

    ax = fig.add_axes(
        [0.065, 0.345, 0.87, 0.51]
    )

    ax.axis("off")

    table = ax.table(
        cellText=rows,
        colLabels=["Parameter", "Configured value"],
        cellLoc="left",
        colLoc="left",
        colWidths=[0.53, 0.47],
        bbox=[0, 0, 1, 1]
    )

    style_table(table, fontsize=9)

    section_heading(
        fig, "Navigation strategies", 0.305
    )

    paragraph(
        fig,
        "A - Conventional: direct navigation using a "
        "fixed reference velocity.",
        0.065, 0.278
    )

    paragraph(
        fig,
        "B - Optimized direct: direct navigation using "
        "an energy-optimized constant reference velocity.",
        0.065, 0.225
    )

    paragraph(
        fig,
        "C - Predictive MPC: repeated route and speed "
        "optimization with low-level PI speed control "
        "and nonlinear vessel dynamics.",
        0.065, 0.172
    )

    paragraph(
        fig,
        "Model parameters are provisional engineering "
        "assumptions, not calibrated vessel specifications.",
        0.065, 0.105,
        fontsize=9,
        color=GRAY
    )

    save_page(pdf, fig)


# ============================================================
# 6. PAGE 3: NUMERICAL COMPARISON
# ============================================================

def style_table(table, fontsize=9):

    table.auto_set_font_size(False)
    table.set_fontsize(fontsize)

    for (row, column), cell in table.get_celld().items():

        cell.set_edgecolor("#D5E4EB")
        cell.set_linewidth(0.5)

        if row == 0:

            cell.set_facecolor(NAVY)

            cell.get_text().set_color(WHITE)
            cell.get_text().set_weight("bold")

        else:

            cell.set_facecolor(
                WHITE if row % 2 else LIGHT
            )

            cell.get_text().set_color(DARK)


def page_comparison(pdf, data):

    fig = new_page(
        "Engineering Comparison", 3
    )

    summary = data["summary"]

    metrics = [
        ("Mission status", "status", None),
        ("Energy (Wh)", "total_energy_wh", 2),
        ("Propulsion (Wh)", "propulsion_energy_wh", 2),
        ("Auxiliary (Wh)", "auxiliary_energy_wh", 2),
        ("Duration (min)", "duration_min", 2),
        ("Distance (km)", "distance_km", 3),
        ("Average power (W)", "average_power_w", 2),
        ("Peak power (W)", "peak_power_w", 2),
        ("Energy (Wh/km)", "energy_per_km", 2),
        ("Final SOC (%)", "final_soc_percent", 2),
        ("Goal error (m)", "goal_error_m", 3),
        ("Deadline margin (s)", "deadline_margin_s", 2),
        ("MPC solves", "mpc_solves", 0),
        ("Reserve released", "reserve_released", None)
    ]

    rows = []

    for label, key, decimals in metrics:

        values = []

        for method in METHODS:

            value = summary.loc[method, key]

            values.append(
                str(value)
                if decimals is None
                else number(value, decimals)
            )

        rows.append([label] + values)

    ax = fig.add_axes(
        [0.065, 0.365, 0.87, 0.49]
    )

    ax.axis("off")

    table = ax.table(
        cellText=rows,
        colLabels=[
            "Metric",
            "Conventional",
            "Optimized",
            "MPC"
        ],
        cellLoc="center",
        colWidths=[0.40, 0.20, 0.20, 0.20],
        bbox=[0, 0, 1, 1]
    )

    style_table(table, fontsize=8.5)

    section_heading(
        fig, "Pairwise energy comparison", 0.325
    )

    pairs = (
        ("CONVENTIONAL", "OPTIMIZED_DIRECT",
         "A vs B"),

        ("CONVENTIONAL", "MPC",
         "A vs C"),

        ("OPTIMIZED_DIRECT", "MPC",
         "B vs C")
    )

    comparison_rows = []

    for reference, candidate, label in pairs:

        comparison = get_comparison(
            data, reference, candidate
        )

        if comparison is None:

            comparison_rows.append(
                [label, "N/A", "N/A", "N/A"]
            )

        else:

            comparison_rows.append([
                label,
                number(comparison["energy_saved_wh"]),
                saving_text(comparison),
                number(
                    comparison["additional_duration_min"]
                )
            ])

    ax2 = fig.add_axes(
        [0.065, 0.175, 0.87, 0.12]
    )

    ax2.axis("off")

    table2 = ax2.table(
        cellText=comparison_rows,
        colLabels=[
            "Comparison",
            "Saved (Wh)",
            "Saving",
            "Extra time (min)"
        ],
        cellLoc="center",
        bbox=[0, 0, 1, 1]
    )

    style_table(table2, fontsize=8.5)

    paragraph(
        fig,
        "N/A indicates an unavailable or non-comparable "
        "result. Failed or incomplete missions must not "
        "be interpreted as successful energy savings.",
        0.065, 0.125,
        fontsize=9,
        color=GRAY
    )

    save_page(pdf, fig)


# ============================================================
# 7. GRAPH PAGE UTILITIES
# ============================================================

def insert_graph(fig, path, bounds):

    if not path.is_file():
        raise FileNotFoundError(path)

    image = plt.imread(path)

    ax = fig.add_axes(bounds)

    ax.imshow(image)
    ax.axis("off")


def single_graph_page(
    pdf, directory, page_number,
    title, filename, explanation
):

    fig = new_page(title, page_number)

    insert_graph(
        fig,
        directory / "graphs" / filename,
        [0.045, 0.255, 0.91, 0.60]
    )

    section_heading(
        fig, "Engineering interpretation", 0.215
    )

    paragraph(
        fig,
        explanation,
        0.065, 0.185
    )

    save_page(pdf, fig)


def double_graph_page(
    pdf, directory, page_number,
    title, first, second, explanation
):

    fig = new_page(title, page_number)

    insert_graph(
        fig,
        directory / "graphs" / first,
        [0.055, 0.515, 0.89, 0.345]
    )

    insert_graph(
        fig,
        directory / "graphs" / second,
        [0.055, 0.155, 0.89, 0.345]
    )

    paragraph(
        fig,
        explanation,
        0.065, 0.125,
        fontsize=9
    )

    save_page(pdf, fig)


# ============================================================
# 8. PAGES 4-8: ENGINEERING VISUALIZATIONS
# ============================================================

def pages_visualizations(pdf, directory):

    single_graph_page(
        pdf, directory, 4,
        "Executed Vessel Trajectories",
        GRAPH_FILES[0],

        "The trajectories represent executed simulated "
        "vessel positions rather than geometric route "
        "predictions. MPC replanning markers indicate "
        "sampled locations where the optimization count "
        "increased. The objective is energy reduction, "
        "not necessarily minimum travel distance."
    )

    double_graph_page(
        pdf, directory, 5,
        "Energy and Battery SOC",
        GRAPH_FILES[1],
        GRAPH_FILES[3],

        "Cumulative energy and battery SOC are recorded "
        "throughout each simulated mission. Curves end "
        "at their respective terminal states."
    )

    double_graph_page(
        pdf, directory, 6,
        "Power and Wind Exposure",
        GRAPH_FILES[2],
        GRAPH_FILES[5],

        "Electrical power depends on propulsion demand "
        "and auxiliary loads. True wind speed, relative "
        "wind direction and vessel velocity influence "
        "the aerodynamic force."
    )

    single_graph_page(
        pdf, directory, 7,
        "PI Speed Controller",
        GRAPH_FILES[4],

        "The low-level PI controller tracks the reference "
        "velocity supplied by each navigation strategy. "
        "The predictive controller can change its "
        "reference during the mission. Short transients "
        "may be under-resolved at the logging interval."
    )

    double_graph_page(
        pdf, directory, 8,
        "Energy and Performance",
        GRAPH_FILES[6],
        GRAPH_FILES[7],

        "Propulsion and auxiliary energy are evaluated "
        "separately. Longer missions accumulate additional "
        "auxiliary consumption, which must be considered "
        "when optimizing vessel speed."
    )


# ============================================================
# 9. PAGE 9: DYNAMIC ENGINEERING CONCLUSIONS
# ============================================================

def page_conclusions(pdf, data):

    fig = new_page(
        "Conclusions and Limitations", 9
    )

    summary = data["summary"]
    mpc = summary.loc["C"]

    ac = get_comparison(
        data, "CONVENTIONAL", "MPC"
    )

    bc = get_comparison(
        data, "OPTIMIZED_DIRECT", "MPC"
    )

    section_heading(
        fig, "Mission outcome", 0.855
    )

    paragraph(
        fig,
        f'The MPC simulation terminated with status '
        f'{mpc["status"]}, consuming '
        f'{number(mpc["total_energy_wh"])} Wh over '
        f'{number(mpc["distance_km"], 3)} km. '
        f'The final battery SOC was '
        f'{number(mpc["final_soc_percent"])}%.',
        0.065, 0.825
    )

    section_heading(
        fig, "Energy performance", 0.735
    )

    if ac is not None and bc is not None:

        conclusion = (
            "The signed energy saving relative to "
            f"conventional navigation was "
            f"{saving_text(ac)}. Relative to optimized "
            f"direct navigation, it was "
            f"{saving_text(bc)}. Negative savings "
            "indicate increased consumption."
        )

    else:

        conclusion = (
            "One or more comparisons are unavailable. "
            "No general energy-saving conclusion can "
            "be drawn from incomplete comparisons."
        )

    paragraph(
        fig, conclusion,
        0.065, 0.705
    )

    section_heading(
        fig, "Time and distance trade-off", 0.615
    )

    if bc is not None:

        tradeoff = (
            "Compared with optimized direct navigation, "
            "the MPC duration difference was "
            f'{number(bc["additional_duration_min"])} min '
            "and the distance difference was "
            f'{number(bc["additional_distance_km"], 3)} km. '
            "These differences must be considered "
            "alongside energy consumption."
        )

    else:

        tradeoff = (
            "A completed-mission comparison is required "
            "to assess the time and distance trade-off."
        )

    paragraph(
        fig, tradeoff,
        0.065, 0.585
    )

    section_heading(
        fig, "Deadline performance", 0.495
    )

    paragraph(
        fig,
        f'The recorded terminal deadline margin was '
        f'{number(mpc["deadline_margin_s"])} s. '
        f'The MPC optimization count was '
        f'{number(mpc["mpc_solves"], 0)}. '
        f'Planning reserve released: '
        f'{mpc["reserve_released"]}.',
        0.065, 0.465
    )

    section_heading(
        fig, "Modelling limitations", 0.375
    )

    limitations = (
        "- Modelled wind conditions, not onboard measurements.\n"
        "- Provisional vessel mass and resistance parameters.\n"
        "- Simplified aerodynamic drag and propulsion model.\n"
        "- Constant propulsion efficiency approximation.\n"
        "- No complete lateral vessel or wave dynamics.\n"
        "- No coastline or obstacle avoidance constraints.\n"
        "- Sampled graphs may not resolve all power peaks.\n"
        "- No experimental validation on a physical vessel."
    )

    fig.text(
        0.065, 0.345,
        limitations,
        fontsize=10,
        color=DARK,
        va="top",
        linespacing=1.65
    )

    paragraph(
        fig,
        "This report is intended exclusively for software "
        "development, numerical experiments and engineering "
        "analysis. It must not be used for real-world "
        "maritime navigation.",
        0.065, 0.115,
        fontsize=9,
        color=GRAY
    )

    save_page(pdf, fig)


# ============================================================
# 10. AUTOMATIC PDF GENERATION
# ============================================================

def waypoint_pages(pdf, data):
    points = data["metadata"]["mission_config"].get("mandatory_waypoints") or []
    for offset in range(0, len(points), 12):
        fig = new_page("Mandatory Waypoint Arrivals", 10 + offset // 12)
        rows = []
        for i, point in enumerate(points[offset:offset+12], offset):
            for method in METHODS:
                raw = data["summary"].loc[method].get("reached_waypoints_json", "[]")
                events = json.loads(raw) if isinstance(raw, str) else []
                event = next((e for e in events if e["index"] == i), None)
                rows.append([str(i+1), method, f"{point[0]:.1f}, {point[1]:.1f}",
                    number(event["time_s"]/60) if event else "Not reached",
                    number(event["energy_wh"], 3) if event else "N/A",
                    number(event["error_m"], 3) if event else "N/A"])
        ax = fig.add_axes([.065,.12,.87,.73]); ax.axis("off")
        table = ax.table(cellText=rows, colLabels=["WP", "Method", "East, north (m)", "Time (min)", "Energy (Wh)", "Error (m)"], cellLoc="center", bbox=[0,0,1,1])
        style_table(table, fontsize=8)
        save_page(pdf, fig)


def generate_report(directory):

    directory = Path(directory)

    data = load_mission_data(directory)

    global TOTAL_PAGES
    points = data["metadata"]["mission_config"].get("mandatory_waypoints") or []
    TOTAL_PAGES = 9 + (math.ceil(len(points)/12) if len(points)>1 else 0)

    # Regenerate graphs to ensure that the report
    # always reflects the current mission datasets.

    graph_paths = generate_all_graphs(directory)

    if len(graph_paths) != len(GRAPH_FILES):
        raise RuntimeError(
            "Incomplete graph generation"
        )

    output = directory / "mission_report.pdf"

    temporary = directory / "mission_report.tmp.pdf"

    try:

        with PdfPages(
            temporary,
            metadata={
                "Title": "SAILWINT Mission Performance Report",
                "Author": "SAILWINT Simulation",
                "Subject": "Energy-aware navigation comparison",
                "Keywords": "MPC, vessel, energy, simulation"
            }
        ) as pdf:

            page_executive_summary(pdf, data)

            page_configuration(pdf, data)

            page_comparison(pdf, data)

            pages_visualizations(pdf, directory)

            page_conclusions(pdf, data)
            if len(points)>1:
                waypoint_pages(pdf, data)

            if pdf.get_pagecount() != TOTAL_PAGES:

                raise RuntimeError(
                    "Incorrect report page count"
                )

        # Replace the final report only after the
        # complete temporary PDF has been written.

        temporary.replace(output)

    finally:

        if temporary.exists():
            temporary.unlink()

    print("PDF report generated:", output)

    return output


# ============================================================
# 11. INDEPENDENT VALIDATION
# ============================================================

def run_tests():

    directory = Path(
        "data/analysis_tests/comparison_5km"
    )

    print("SAILWINT AUTOMATIC PDF REPORT GENERATOR")
    print("=" * 65)

    data = load_mission_data(directory)

    print("Mission data loading: PASSED")

    assert data["metadata"]["simulation_only"] is True

    print("Simulation metadata validation: PASSED")

    ac = get_comparison(
        data, "CONVENTIONAL", "MPC"
    )

    bc = get_comparison(
        data, "OPTIMIZED_DIRECT", "MPC"
    )

    assert ac is not None
    assert bc is not None

    assert math.isclose(
        float(ac["energy_saving_percent"]),
        100 * (
            data["summary"].loc["A", "total_energy_wh"]
            -
            data["summary"].loc["C", "total_energy_wh"]
        ) /
        data["summary"].loc["A", "total_energy_wh"]
    )

    print("Dynamic comparison values: PASSED")

    output = generate_report(directory)

    assert output.is_file()

    assert output.stat().st_size > 10000

    print("PDF file generation: PASSED")

    with output.open("rb") as file:

        assert file.read(5) == b"%PDF-"

        file.seek(-128, 2)

        assert b"%%EOF" in file.read()

    print("PDF structure sanity check: PASSED")

    assert not (
        directory / "mission_report.tmp.pdf"
    ).exists()

    print("Temporary file cleanup: PASSED")

    assert not plt.get_fignums()

    print("Matplotlib figure cleanup: PASSED")

    print("Expected report pages:", TOTAL_PAGES)

    print(
        "Report size:",
        round(output.stat().st_size / 1024, 2),
        "KB"
    )

    print("\nALL PDF REPORT TESTS PASSED")


if __name__ == "__main__":
    run_tests()
