"""SAILWINT simulation-only mission visualization."""

import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


# ============================================================
# 1. VISUALIZATION CONFIGURATION
# ============================================================

METHODS = ("A", "B", "C")

LABELS = {
    "A": "Conventional",
    "B": "Optimized direct",
    "C": "Predictive MPC"
}

COLORS = {
    "A": "#E39A35",
    "B": "#8267C7",
    "C": "#0891B2"
}

plt.rcParams.update({
    "figure.figsize": (12, 7),
    "figure.dpi": 120,
    "savefig.dpi": 200,
    "font.size": 11,
    "axes.titlesize": 15,
    "axes.labelsize": 12,
    "axes.grid": True,
    "grid.alpha": 0.20,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "legend.frameon": False,
    "lines.linewidth": 2.0
})


# ============================================================
# 2. LOAD MISSION DATA
# ============================================================

def load_mission_data(directory):

    directory = Path(directory)

    histories = {}

    required_columns = {
        "time_s",
        "status",
        "x_m",
        "y_m",
        "speed_mps",
        "reference_speed_mps",
        "electrical_power_w",
        "energy_wh",
        "soc_percent",
        "wind_speed_mps",
        "mpc_solves"
    }

    for method in METHODS:

        path = directory / f"mission_{method}.csv"

        data = pd.read_csv(path)

        if data.empty:
            raise ValueError(f"Empty dataset: {path}")

        missing = required_columns - set(data.columns)

        if missing:
            raise ValueError(
                f"Missing columns in {path}: {missing}"
            )

        if not data["time_s"].is_monotonic_increasing:
            raise ValueError(
                f"Non-monotonic simulation time: {path}"
            )

        if not data["energy_wh"].is_monotonic_increasing:
            raise ValueError(
                f"Non-monotonic energy: {path}"
            )

        numeric_columns = required_columns - {"status"}

        for column in numeric_columns:

            values = data[column].to_numpy(dtype=float)

            if not np.isfinite(values).all():
                raise ValueError(
                    f"Invalid {column} in {path}"
                )

        data["time_min"] = data["time_s"] / 60.0

        histories[method] = data

    summary = pd.read_csv(
        directory / "mission_summary.csv"
    ).set_index("strategy")

    if (
        not summary.index.is_unique
        or set(summary.index) != set(METHODS)
    ):
        raise ValueError("Invalid strategy summary")

    comparisons = pd.read_csv(
        directory / "energy_comparison.csv"
    )

    with (directory / "mission_metadata.json").open(
        encoding="utf-8"
    ) as file:

        metadata = json.load(file)

    if metadata.get("simulation_only") is not True:
        raise ValueError("Simulation-only data required")

    for method in METHODS:

        final = histories[method].iloc[-1]
        row = summary.loc[method]

        if final["status"] != row["status"]:
            raise ValueError(
                f"Status mismatch: {method}"
            )

        if not np.isclose(
            final["energy_wh"],
            row["total_energy_wh"]
        ):
            raise ValueError(
                f"Energy mismatch: {method}"
            )

    return {
        "histories": histories,
        "summary": summary,
        "comparisons": comparisons,
        "metadata": metadata
    }


# ============================================================
# 3. COMMON PLOT UTILITIES
# ============================================================

def method_label(data, method):

    status = data["summary"].loc[method, "status"]

    if status == "SUCCESS":
        return LABELS[method]

    return f"{LABELS[method]} ({status})"


def save_figure(fig, directory, filename):

    directory = Path(directory)

    directory.mkdir(
        parents=True,
        exist_ok=True
    )

    path = directory / filename

    fig.text(
        0.99,
        0.01,
        "SAILWINT | Numerical simulation only",
        ha="right",
        fontsize=8,
        color="gray"
    )

    fig.tight_layout(
        rect=(0, 0.035, 1, 0.98)
    )

    fig.savefig(
        path,
        bbox_inches="tight",
        facecolor="white"
    )

    plt.close(fig)

    print("Graph generated:", path)

    return path


def add_deadline(ax, data):

    deadline = (
        data["metadata"]["mission_config"]
        ["deadline"] / 60.0
    )

    ax.axvline(
        deadline,
        color="gray",
        linestyle="--",
        linewidth=1.3,
        label="Mission deadline"
    )


# ============================================================
# 4. EXECUTED VESSEL TRAJECTORIES
# ============================================================

def plot_trajectories(data, directory):

    fig, ax = plt.subplots()

    config = data["metadata"]["mission_config"]

    start = config["start"]
    goal = config["goal"]

    points = [start] + list(config.get("mandatory_waypoints") or [goal])
    ax.plot(
        [p[0] / 1000 for p in points],
        [p[1] / 1000 for p in points],
        linestyle="--",
        color="gray",
        linewidth=1.0,
        label="Mandatory direct route"
    )

    for method in METHODS:

        history = data["histories"][method]

        ax.plot(
            history["x_m"] / 1000,
            history["y_m"] / 1000,
            color=COLORS[method],
            label=method_label(data, method)
        )

        final = history.iloc[-1]

        ax.scatter(
            final["x_m"] / 1000,
            final["y_m"] / 1000,
            color=COLORS[method],
            s=35,
            zorder=5
        )

    ax.scatter(
        start[0] / 1000,
        start[1] / 1000,
        color="green",
        marker="o",
        s=100,
        label="Start",
        zorder=6
    )

    ax.scatter(
        goal[0] / 1000,
        goal[1] / 1000,
        color="black",
        marker="*",
        s=180,
        label="Destination",
        zorder=6
    )

    for i, point in enumerate(points[1:], 1):
        ax.scatter(point[0]/1000, point[1]/1000, marker="x", color="black", zorder=8)
        ax.annotate(f"WP{i}", (point[0]/1000, point[1]/1000), xytext=(5, 8), textcoords="offset points")

    # Identify MPC replanning locations.

    mpc = data["histories"]["C"]

    replans = mpc[
        mpc["mpc_solves"].diff().fillna(0) > 0
    ]

    ax.scatter(
        replans["x_m"] / 1000,
        replans["y_m"] / 1000,
        color=COLORS["C"],
        edgecolors="white",
        marker="D",
        s=45,
        label="MPC replanning samples",
        zorder=7
    )

    ax.set_title("Executed Vessel Trajectories")

    ax.set_xlabel("East position (km)")
    ax.set_ylabel("North position (km)")

    ax.set_aspect("equal", adjustable="datalim")

    ax.legend()

    return save_figure(
        fig,
        directory,
        "01_vessel_trajectories.png"
    )


# ============================================================
# 5. CUMULATIVE ENERGY
# ============================================================

def plot_cumulative_energy(data, directory):

    fig, ax = plt.subplots()

    for method in METHODS:

        history = data["histories"][method]

        ax.plot(
            history["time_min"],
            history["energy_wh"],
            color=COLORS[method],
            label=method_label(data, method)
        )

        final = history.iloc[-1]

        ax.scatter(
            final["time_min"],
            final["energy_wh"],
            color=COLORS[method],
            s=45
        )

        ax.annotate(
            f'{final["energy_wh"]:.2f} Wh',
            (
                final["time_min"],
                final["energy_wh"]
            ),
            xytext=(5, 8),
            textcoords="offset points",
            color=COLORS[method]
        )

    add_deadline(ax, data)

    ax.set_title("Cumulative Electrical Energy")

    ax.set_xlabel("Simulation time (min)")
    ax.set_ylabel("Energy consumed (Wh)")

    ax.set_ylim(bottom=0)

    ax.legend()

    return save_figure(
        fig,
        directory,
        "02_cumulative_energy.png"
    )


# ============================================================
# 6. ELECTRICAL POWER
# ============================================================

def plot_electrical_power(data, directory):

    fig, ax = plt.subplots()

    for method in METHODS:

        history = data["histories"][method]

        peak = data["summary"].loc[
            method, "peak_power_w"
        ]

        ax.plot(
            history["time_min"],
            history["electrical_power_w"],
            color=COLORS[method],
            label=(
                f"{method_label(data, method)} "
                f"| peak {peak:.1f} W"
            )
        )

    ax.set_title("Electrical Power Demand")

    ax.set_xlabel("Simulation time (min)")
    ax.set_ylabel("Electrical power (W)")

    ax.set_ylim(bottom=0)

    ax.legend()

    return save_figure(
        fig,
        directory,
        "03_electrical_power.png"
    )


# ============================================================
# 7. BATTERY STATE OF CHARGE
# ============================================================

def plot_battery_soc(data, directory):

    fig, ax = plt.subplots()

    for method in METHODS:

        history = data["histories"][method]

        ax.plot(
            history["time_min"],
            history["soc_percent"],
            color=COLORS[method],
            label=method_label(data, method)
        )

        final = history.iloc[-1]

        ax.annotate(
            f'{final["soc_percent"]:.2f}%',
            (
                final["time_min"],
                final["soc_percent"]
            ),
            xytext=(5, -12),
            textcoords="offset points",
            color=COLORS[method]
        )

    add_deadline(ax, data)

    ax.set_title("Battery State of Charge")

    ax.set_xlabel("Simulation time (min)")
    ax.set_ylabel("Battery SOC (%)")

    ax.set_ylim(0, 103)

    ax.legend()

    return save_figure(
        fig,
        directory,
        "04_battery_soc.png"
    )


# ============================================================
# 8. VELOCITY TRACKING
# ============================================================

def plot_velocity_tracking(data, directory):

    fig, axes = plt.subplots(
        3,
        1,
        figsize=(12, 10),
        sharex=True
    )

    for ax, method in zip(axes, METHODS):

        history = data["histories"][method]

        ax.plot(
            history["time_min"],
            history["speed_mps"],
            color=COLORS[method],
            label="Actual velocity"
        )

        ax.step(
            history["time_min"],
            history["reference_speed_mps"],
            where="post",
            color="black",
            linestyle="--",
            linewidth=1.3,
            label="Reference velocity"
        )

        ax.set_title(
            method_label(data, method)
        )

        ax.set_ylabel("Speed (m/s)")

        ax.legend(loc="upper right")

    axes[-1].set_xlabel("Simulation time (min)")

    fig.suptitle(
        "PI Speed Controller Tracking Performance",
        fontsize=16
    )

    return save_figure(
        fig,
        directory,
        "05_velocity_tracking.png"
    )


# ============================================================
# 9. WIND EXPOSURE
# ============================================================

def plot_wind_exposure(data, directory):

    fig, ax = plt.subplots()

    for method in METHODS:

        history = data["histories"][method]

        ax.plot(
            history["time_min"],
            history["wind_speed_mps"],
            color=COLORS[method],
            label=method_label(data, method)
        )

    ax.set_title("Local True Wind Exposure")

    ax.set_xlabel("Simulation time (min)")
    ax.set_ylabel("True wind speed (m/s)")

    ax.set_ylim(bottom=0)

    ax.legend()

    return save_figure(
        fig,
        directory,
        "06_wind_exposure.png"
    )


# ============================================================
# 10. ENERGY BREAKDOWN
# ============================================================

def plot_energy_breakdown(data, directory):

    fig, ax = plt.subplots()

    summary = data["summary"].loc[list(METHODS)]

    propulsion = summary[
        "propulsion_energy_wh"
    ].to_numpy()

    auxiliary = summary[
        "auxiliary_energy_wh"
    ].to_numpy()

    x = np.arange(len(METHODS))

    ax.bar(
        x,
        propulsion,
        color="#E39A35",
        width=0.55,
        label="Propulsion energy"
    )

    ax.bar(
        x,
        auxiliary,
        bottom=propulsion,
        color="#0891B2",
        width=0.55,
        label="Auxiliary energy"
    )

    totals = propulsion + auxiliary

    for i, total in enumerate(totals):

        ax.text(
            i,
            total + max(totals) * 0.025,
            f"{total:.2f} Wh",
            ha="center",
            fontweight="bold"
        )

    ax.set_xticks(
        x,
        [
            method_label(data, method)
            for method in METHODS
        ]
    )

    ax.set_ylim(
        0,
        max(1.0, max(totals) * 1.15)
    )

    ax.set_title("Electrical Energy Breakdown")

    ax.set_ylabel("Energy consumed (Wh)")

    ax.legend()

    return save_figure(
        fig,
        directory,
        "07_energy_breakdown.png"
    )


# ============================================================
# 11. PERFORMANCE DASHBOARD
# ============================================================

def plot_performance_comparison(data, directory):

    fig, axes = plt.subplots(
        2,
        2,
        figsize=(14, 10)
    )

    summary = data["summary"].loc[list(METHODS)]

    metrics = (
        (
            "total_energy_wh",
            "Total energy",
            "Wh"
        ),
        (
            "duration_min",
            "Mission duration",
            "min"
        ),
        (
            "distance_km",
            "Distance travelled",
            "km"
        ),
        (
            "peak_power_w",
            "Peak electrical power",
            "W"
        )
    )

    for ax, (key, title, unit) in zip(
        axes.flat,
        metrics
    ):

        values = summary[key].to_numpy()

        bars = ax.bar(
            range(len(METHODS)),
            values,
            color=[
                COLORS[m] for m in METHODS
            ],
            width=0.6
        )

        ax.bar_label(
            bars,
            fmt="%.2f",
            padding=4
        )

        ax.set_xticks(
            range(len(METHODS)),
            [
                method_label(data, m)
                for m in METHODS
            ],
            fontsize=9
        )

        ax.set_ylim(
            0,
            max(1.0, max(values) * 1.18)
        )

        ax.set_title(title)

        ax.set_ylabel(unit)

    fig.suptitle(
        "SAILWINT Navigation Performance Comparison",
        fontsize=17,
        fontweight="bold"
    )

    return save_figure(
        fig,
        directory,
        "08_performance_comparison.png"
    )


# ============================================================
# 12. AUTOMATIC GRAPH GENERATION
# ============================================================

def generate_all_graphs(directory):

    directory = Path(directory)

    data = load_mission_data(directory)

    output = directory / "graphs"

    functions = (
        plot_trajectories,
        plot_cumulative_energy,
        plot_electrical_power,
        plot_battery_soc,
        plot_velocity_tracking,
        plot_wind_exposure,
        plot_energy_breakdown,
        plot_performance_comparison
    )

    paths = []

    for function in functions:

        paths.append(
            function(data, output)
        )

    return paths


# ============================================================
# 13. INDEPENDENT VALIDATION
# ============================================================

def run_tests():

    directory = Path(
        "data/analysis_tests/comparison_5km"
    )

    print("SAILWINT AUTOMATIC GRAPH GENERATOR")
    print("=" * 65)

    data = load_mission_data(directory)

    print("Mission data loading: PASSED")

    for method in METHODS:

        history = data["histories"][method]

        print(
            f"Method {method}: "
            f"{len(history)} engineering samples"
        )

    paths = generate_all_graphs(directory)

    assert len(paths) == 8

    for path in paths:

        assert path.is_file()
        assert path.stat().st_size > 0

        image = plt.imread(path)

        assert image.ndim in (2, 3)
        assert image.shape[0] > 100
        assert image.shape[1] > 100

    print("All eight graphs generated: PASSED")
    print("Image readability: PASSED")

    assert not plt.get_fignums()

    print("Matplotlib figure cleanup: PASSED")

    print("\nALL VISUALIZATION TESTS PASSED")


if __name__ == "__main__":
    run_tests()
