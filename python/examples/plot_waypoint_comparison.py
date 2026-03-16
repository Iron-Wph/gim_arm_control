#!/usr/bin/env python3
"""Plot and compare waypoint evaluation results from PD vs Momentum Observer control modes."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd


def load_csv(filepath: str) -> pd.DataFrame:
    """Load a waypoint evaluation CSV file."""
    return pd.read_csv(filepath)


def plot_comparison(
    df_pd: pd.DataFrame, df_mo: pd.DataFrame, output_path: str | None = None
):
    """Plot comparison of PD and Momentum Observer control modes.

    Args:
        df_pd: DataFrame with PD position control results
        df_mo: DataFrame with Momentum Observer results
        output_path: Optional path to save the figure
    """
    fig, axes = plt.subplots(2, 3, figsize=(14, 8))

    # Colors
    pd_color = "#1f77b4"  # Blue
    mo_color = "#ff7f0e"  # Orange
    cmd_color = "#2ca02c"  # Green

    axes_labels = ["X", "Y", "Z"]

    # Top row: EEF Position vs Time
    for i, axis in enumerate(axes_labels):
        ax = axes[0, i]
        col_cmd = f"cmd_eef_{axis.lower()}"
        col_meas = f"meas_eef_{axis.lower()}"

        # Commanded position (use PD data as reference, should be same for both)
        ax.plot(
            df_pd["timestamp"],
            df_pd[col_cmd],
            "--",
            color=cmd_color,
            linewidth=1.5,
            label="Commanded",
            alpha=0.8,
        )

        # Measured positions
        ax.plot(
            df_pd["timestamp"],
            df_pd[col_meas],
            "-",
            color=pd_color,
            linewidth=1,
            label="PD Position",
            alpha=0.8,
        )
        ax.plot(
            df_mo["timestamp"],
            df_mo[col_meas],
            "-",
            color=mo_color,
            linewidth=1,
            label="Momentum Obs.",
            alpha=0.8,
        )

        ax.set_xlabel("Time (s)")
        ax.set_ylabel(f"EEF {axis} Position (m)")
        ax.set_title(f"End Effector {axis} Position")
        ax.legend(loc="best", fontsize=8)
        ax.grid(True, alpha=0.3)

        # Add phase transition lines
        _add_phase_lines(ax, df_pd)

    # Bottom row: Position Error vs Time
    for i, axis in enumerate(axes_labels):
        ax = axes[1, i]
        col_error = f"error_eef_{axis.lower()}"

        ax.plot(
            df_pd["timestamp"],
            df_pd[col_error] * 1000,
            "-",
            color=pd_color,
            linewidth=1,
            label="PD Position",
            alpha=0.8,
        )
        ax.plot(
            df_mo["timestamp"],
            df_mo[col_error] * 1000,
            "-",
            color=mo_color,
            linewidth=1,
            label="Momentum Obs.",
            alpha=0.8,
        )

        ax.axhline(y=0, color="gray", linestyle=":", linewidth=0.5)

        ax.set_xlabel("Time (s)")
        ax.set_ylabel(f"EEF {axis} Error (mm)")
        ax.set_title(f"End Effector {axis} Tracking Error")
        ax.legend(loc="best", fontsize=8)
        ax.grid(True, alpha=0.3)

        # Add phase transition lines
        _add_phase_lines(ax, df_pd)

    plt.suptitle(
        "Waypoint Tracking: PD Position Control vs Momentum Observer", fontsize=12
    )
    plt.tight_layout()

    if output_path:
        plt.savefig(output_path, dpi=150, bbox_inches="tight")
        print(f"Saved figure to {output_path}")
    else:
        plt.show()


def plot_step_response_z(
    df_pd: pd.DataFrame, df_mo: pd.DataFrame, output_path: str | None = None
):
    """Plot Z position step response comparison, zoomed in on step phases.

    Args:
        df_pd: DataFrame with PD position control results
        df_mo: DataFrame with Momentum Observer results
        output_path: Optional path to save the figure
    """
    # Filter to step response phases only
    step_phases = ["step_up_1", "step_down_1", "step_up_2", "step_down_2"]
    df_pd_step = df_pd[df_pd["phase"].isin(step_phases)].copy()
    df_mo_step = df_mo[df_mo["phase"].isin(step_phases)].copy()

    if df_pd_step.empty or df_mo_step.empty:
        print("Warning: No step response data found in CSV files")
        return

    # Colors
    pd_color = "#1f77b4"  # Blue
    mo_color = "#ff7f0e"  # Orange
    cmd_color = "#2ca02c"  # Green

    fig, axes = plt.subplots(2, 1, figsize=(10, 7))

    # Top: Z Position
    ax = axes[0]
    ax.plot(
        df_pd_step["timestamp"],
        df_pd_step["cmd_eef_z"] * 1000,
        "--",
        color=cmd_color,
        linewidth=2,
        label="Commanded",
        alpha=0.9,
    )
    ax.plot(
        df_pd_step["timestamp"],
        df_pd_step["meas_eef_z"] * 1000,
        "-",
        color=pd_color,
        linewidth=1.5,
        label="PD Position",
        alpha=0.8,
    )
    ax.plot(
        df_mo_step["timestamp"],
        df_mo_step["meas_eef_z"] * 1000,
        "-",
        color=mo_color,
        linewidth=1.5,
        label="Momentum Obs.",
        alpha=0.8,
    )

    ax.set_xlabel("Time (s)", fontsize=16)
    ax.set_ylabel("EEF Z Position (mm)", fontsize=16)
    ax.legend(loc="best", fontsize=14)
    ax.tick_params(axis="both", labelsize=14)
    ax.grid(True, alpha=0.3)
    _add_phase_lines(ax, df_pd_step)

    # Bottom: Z Error
    ax = axes[1]
    ax.plot(
        df_pd_step["timestamp"],
        df_pd_step["error_eef_z"] * 1000,
        "-",
        color=pd_color,
        linewidth=1.5,
        label="PD Position",
        alpha=0.8,
    )
    ax.plot(
        df_mo_step["timestamp"],
        df_mo_step["error_eef_z"] * 1000,
        "-",
        color=mo_color,
        linewidth=1.5,
        label="Momentum Obs.",
        alpha=0.8,
    )
    ax.axhline(y=0, color="gray", linestyle=":", linewidth=1)

    ax.set_xlabel("Time (s)", fontsize=16)
    ax.set_ylabel("EEF Z Error (mm)", fontsize=16)
    ax.legend(loc="best", fontsize=14)
    ax.tick_params(axis="both", labelsize=14)
    ax.grid(True, alpha=0.3)
    _add_phase_lines(ax, df_pd_step)

    plt.tight_layout()

    if output_path:
        # Insert '_step' before extension
        p = Path(output_path)
        step_path = p.parent / f"{p.stem}_step{p.suffix}"
        plt.savefig(step_path, dpi=150, bbox_inches="tight")
        print(f"Saved step response figure to {step_path}")
    else:
        plt.show()


def _add_phase_lines(ax, df: pd.DataFrame):
    """Add vertical lines at phase transitions."""
    phases = df["phase"].values
    timestamps = df["timestamp"].values

    # Find phase transition points
    transition_times = []
    transition_labels = []
    prev_phase = phases[0]

    for i, phase in enumerate(phases):
        if phase != prev_phase:
            transition_times.append(timestamps[i])
            transition_labels.append(phase)
            prev_phase = phase

    # Draw vertical lines and labels
    y_min, y_max = ax.get_ylim()
    for t, label in zip(transition_times, transition_labels):
        ax.axvline(x=t, color="gray", linestyle="--", linewidth=0.8, alpha=0.5)
        # Add phase label at top
        ax.text(
            t, y_max, label, rotation=90, verticalalignment="top", fontsize=6, alpha=0.7
        )


def main():
    parser = argparse.ArgumentParser(
        description="Plot comparison of waypoint evaluation results from PD vs Momentum Observer modes"
    )
    parser.add_argument(
        "--pd",
        type=str,
        default="waypoint_eval_pd.csv",
        help="Path to PD mode CSV file (default: waypoint_eval_pd.csv)",
    )
    parser.add_argument(
        "--mo",
        type=str,
        default="waypoint_eval_mo.csv",
        help="Path to Momentum Observer mode CSV file (default: waypoint_eval_mo.csv)",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=str,
        default=None,
        help="Output image file path (optional, shows interactive plot if not provided)",
    )

    args = parser.parse_args()

    # Resolve paths relative to script location if needed
    script_dir = Path(__file__).parent.parent  # python/ directory

    pd_path = Path(args.pd)
    mo_path = Path(args.mo)

    # If paths don't exist, try relative to python/ directory
    if not pd_path.exists():
        pd_path = script_dir / args.pd
    if not mo_path.exists():
        mo_path = script_dir / args.mo

    if not pd_path.exists():
        print(f"Error: PD CSV file not found: {args.pd}")
        return 1
    if not mo_path.exists():
        print(f"Error: MO CSV file not found: {args.mo}")
        return 1

    print(f"Loading PD data from: {pd_path}")
    df_pd = load_csv(pd_path)
    print(f"  Loaded {len(df_pd)} samples")

    print(f"Loading MO data from: {mo_path}")
    df_mo = load_csv(mo_path)
    print(f"  Loaded {len(df_mo)} samples")

    plot_comparison(df_pd, df_mo, args.output)
    plot_step_response_z(df_pd, df_mo, args.output)

    return 0


if __name__ == "__main__":
    exit(main())
