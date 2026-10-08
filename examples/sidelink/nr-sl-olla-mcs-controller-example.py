#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
#
# SPDX-License-Identifier: NIST-Software
#
"""
Run nr-sl-olla-mcs-controller-example with different NACK step sizes
and plot results of OLLA SINR tracking.

This program is designed to run from the main ns-3 directory.

It runs three simulations with PenaltyStep values of 0.5, 1.0, and 3.0,
then plots the ground truth SINR and the three OLLA SINR estimates
on a single figure.  It produces a figure similar to Fig. 1 of:

    Wiesmayr, Reinhard, et al. "SALAD: Self-adaptive link adaptation."
    arXiv preprint arXiv:2510.05784 (2025).

Each simulation writes a data file named
"olla-example-ch-<channel>-olla-<olla>-step-<step>.dat", and the plot
is saved as "olla-example-sinr-tracking-ch-<channel>-olla-<olla>.png".

The error model of the channel can be set to epa or static, using
the --channel argument.  The error model of the OLLA model (that it
uses to select MCS from SINR estimate) can be set to epa or static
as well.  This allows the configuration of a mismatch of models
that OLLA must correct for.

With the --combined argument, the program instead runs all four
combinations of channel and OLLA error models (12 simulations) and
produces a 2x2 subplot figure saved as
"olla-example-sinr-tracking-combined.png"; the --channel and --olla
arguments are ignored.

Usage:
    python3 contrib/nr/examples/sidelink/nr-sl-olla-mcs-controller-example.py
    python3 contrib/nr/examples/sidelink/nr-sl-olla-mcs-controller-example.py --channel epa --olla static
    python3 contrib/nr/examples/sidelink/nr-sl-olla-mcs-controller-example.py --combined
"""

import argparse
import subprocess
import sys

import matplotlib.pyplot as plt

PENALTY_STEPS = [0.5, 1.0, 3.0]
ERROR_MODELS = ["static", "epa"]

# Plot only the first 2000 slots (2 s); OLLA transient behavior
# settles within this window
PLOT_SLOTS = 2000


def make_filename(penalty_step, channel_model, olla_model):
    """Build output filename for a given parameter combination."""
    return f"olla-example-ch-{channel_model}-olla-{olla_model}-step-{penalty_step}.dat"


def run_simulation(penalty_step, channel_model, olla_model):
    """Run the example with given parameters."""
    output_file = make_filename(penalty_step, channel_model, olla_model)
    print(f"Running: PenaltyStep={penalty_step}, channel={channel_model}, olla={olla_model}")

    cmd = [
        "./ns3",
        "run",
        "nr-sl-olla-mcs-controller-example",
        "--",
        f"--ns3::NrSlOllaMcsController::PenaltyStep={penalty_step}",
        f"--errorModel={channel_model}",
        f"--ollaErrorModel={olla_model}",
        f"--outputFile={output_file}",
    ]

    try:
        result = subprocess.run(cmd, check=True, capture_output=True, text=True)
        print(f"  {result.stdout.strip().splitlines()[-1]}")
        return True
    except subprocess.CalledProcessError as e:
        print(f"  ERROR: Simulation failed with return code {e.returncode}")
        print(f"  stderr: {e.stderr}")
        return False


def read_data_file(filename):
    """Read time, SINR (unfiltered), filtered SINR, and SINR estimate from output file."""
    times = []
    sinr_values = []
    filtered_sinr_values = []
    sinr_est_values = []

    try:
        with open(filename, "r") as f:
            for line in f:
                if line.startswith("#"):
                    continue
                parts = line.strip().split()
                if len(parts) >= 4:
                    times.append(float(parts[0]))
                    sinr_values.append(float(parts[1]))
                    filtered_sinr_values.append(float(parts[2]))
                    sinr_est_values.append(float(parts[3]))
        return times, sinr_values, filtered_sinr_values, sinr_est_values
    except FileNotFoundError:
        print(f"ERROR: File not found: {filename}")
        return None, None, None, None
    except Exception as e:
        print(f"ERROR reading {filename}: {e}")
        return None, None, None, None


def to_slots(times, t0):
    """Convert absolute times to slot indices relative to t0."""
    # The example configures numerology 0, so one slot is 1 ms
    return [(t - t0) * 1000 for t in times]


def run_and_read(channel_model, olla_model):
    """Run all penalty steps for one model combination and read the results.

    Returns a dict mapping penalty step to (times, sinr, filtered_sinr,
    sinr_est) tuples, or exits on simulation failure.
    """
    for step in PENALTY_STEPS:
        if not run_simulation(step, channel_model, olla_model):
            print(f"Aborting due to simulation failure for PenaltyStep={step}")
            sys.exit(1)

    all_data = {}
    for step in PENALTY_STEPS:
        filename = make_filename(step, channel_model, olla_model)
        times, sinr, filtered_sinr, sinr_est = read_data_file(filename)
        if times is not None:
            all_data[step] = (times, sinr, filtered_sinr, sinr_est)
            print(f"  Read {len(times)} data points from {filename}")
    return all_data


def plot_tracking(ax, all_data, small_fonts=False):
    """Plot ground truth and OLLA SINR estimates for one model combination."""
    label_fontsize = 8 if small_fonts else 10
    legend_fontsize = 7 if small_fonts else 8

    first_step = next(iter(all_data))
    times_gt, sinr_gt, _, _ = all_data[first_step]
    t0 = times_gt[0]

    ax.plot(to_slots(times_gt, t0), sinr_gt, "k--", linewidth=1.5, label="Ground truth")

    colors = ["tab:blue", "tab:orange", "tab:red"]
    for i, step in enumerate(PENALTY_STEPS):
        if step in all_data:
            times, _, _, sinr_est = all_data[step]
            ax.plot(
                to_slots(times, t0),
                sinr_est,
                color=colors[i],
                linewidth=0.8,
                alpha=0.8,
                label=f"OLLA ($\\Delta_{{NACK}}$ = {step})",
            )

    ax.set_xlim(0, PLOT_SLOTS)
    ax.set_xlabel("Slot", fontsize=label_fontsize)
    ax.set_ylabel("SINR (dB)", fontsize=label_fontsize)
    ax.legend(loc="best", fontsize=legend_fontsize)
    ax.grid(True, alpha=0.3)
    if small_fonts:
        ax.tick_params(axis="both", which="major", labelsize=7)


def plot_single(channel_model, olla_model):
    """Run one model combination and produce its standalone figure."""
    all_data = run_and_read(channel_model, olla_model)
    if not all_data:
        print("ERROR: No data files could be read")
        sys.exit(1)

    fig, ax = plt.subplots(figsize=(8, 4))
    plot_tracking(ax, all_data)
    ax.set_title(f"OLLA SINR Tracking (channel = {channel_model}; CQI estimation = {olla_model})")

    plt.tight_layout()
    output_filename = f"olla-example-sinr-tracking-ch-{channel_model}-olla-{olla_model}.png"
    plt.savefig(output_filename, dpi=200, bbox_inches="tight")
    print(f"\nPlot saved as: {output_filename}")
    plt.close()


def plot_combined():
    """Run all model combinations and produce the 2x2 subplot figure."""
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))

    combos = [
        (0, 0, "static", "static"),
        (0, 1, "static", "epa"),
        (1, 0, "epa", "static"),
        (1, 1, "epa", "epa"),
    ]

    for row, col, channel_model, olla_model in combos:
        ax = axes[row][col]
        all_data = run_and_read(channel_model, olla_model)
        if all_data:
            plot_tracking(ax, all_data, small_fonts=True)
            ax.set_title(
                f"Channel = {channel_model}; CQI estimation = {olla_model}",
                fontsize=9,
                fontweight="bold",
            )
        else:
            ax.text(0.5, 0.5, "No data", ha="center", va="center", transform=ax.transAxes)

    plt.suptitle(
        "OLLA SINR Tracking with Step Change in Channel Conditions",
        fontsize=12,
        fontweight="bold",
    )
    plt.tight_layout()

    output_filename = "olla-example-sinr-tracking-combined.png"
    plt.savefig(output_filename, dpi=200, bbox_inches="tight")
    print(f"\nPlot saved as: {output_filename}")
    plt.close()


def main():
    parser = argparse.ArgumentParser(description="OLLA SINR tracking plot")
    parser.add_argument(
        "--channel",
        default="static",
        choices=["static", "epa"],
        help="Channel error model (default: static)",
    )
    parser.add_argument(
        "--olla",
        default="static",
        choices=["static", "epa"],
        help="OLLA controller error model (default: static)",
    )
    parser.add_argument(
        "--combined",
        action="store_true",
        help="Run all channel/OLLA error model combinations and produce "
        "a 2x2 subplot figure (--channel and --olla are ignored)",
    )
    args = parser.parse_args()

    if args.combined:
        plot_combined()
    else:
        plot_single(args.channel, args.olla)


if __name__ == "__main__":
    main()
