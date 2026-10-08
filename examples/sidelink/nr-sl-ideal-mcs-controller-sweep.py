#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
#
# SPDX-License-Identifier: NIST-Software
#
"""
Run nr-sl-ideal-mcs-controller-sweep with different margin values and target BLER values,
and plot MCS vs SNR results.

The point of this example is to show how the two main configuration knobs of the
NrSlIdealMcsController affect its MCS selection, plotted as the selected MCS
versus distance (and hence SNR) between transmitter and receiver:

- Varying the margin shows that adding margin causes the controller to select
  the MCS more conservatively: the configured margin (in dB) is subtracted from
  the measured SNR before the TBLER lookup, so at a given distance a larger
  margin yields a lower selected MCS.
- Varying the target BLER shows that when the controller selects an MCS to meet
  a target error rate, a higher (more permissive) target allows the MCS to be
  set more aggressively: at a given distance, a higher target BLER yields a
  higher selected MCS, trading reliability for spectral efficiency.

This program is designed to run from the main ns-3 directory.

This program runs 16 simulations and generates 5 png files from the resulting ns-3 output files,
all with the prefix: "ideal-mcs-controller-". The 5 png files are named:
- ideal-mcs-controller-sweep-epa-margin.png
- ideal-mcs-controller-sweep-epa-target-bler.png
- ideal-mcs-controller-sweep-static-margin.png
- ideal-mcs-controller-sweep-static-target-bler.png
- ideal-mcs-controller-sweep-combined.png (combines all four plots as subplots)
"""

import argparse
import os
import subprocess

import matplotlib.pyplot as plt

# Values to sweep
MARGIN_VALUES = [1, 2, 3, 4]
TARGET_BLER_VALUES = [0.1, 0.01, 0.001, 0.0001]
ERROR_MODELS = ["static", "epa"]

DEFAULT_TARGET_BLER = 0.1
DEFAULT_MARGIN = 0

DISTANCE_TICKS = [100, 300, 500, 700, 900, 1100, 1300, 1500]

MODEL_LABELS = {"static": "static", "epa": "EPA"}


def run_simulation(margin, target_bler, error_model):
    """Run program with specified margin value, target BLER, and error model."""
    print(
        f"Running simulation with Margin={margin} dB, TargetBler={target_bler}, Error Model={error_model}"
    )

    cmd = [
        "./ns3",
        "run",
        "nr-sl-ideal-mcs-controller-sweep",
        "--",
        f"--ns3::NrSlIdealMcsController::Margin={margin}",
        f"--ns3::NrSlIdealMcsController::TargetBler={target_bler}",
        f"--errorModel={error_model}",
    ]

    try:
        result = subprocess.run(cmd, check=True, capture_output=True, text=True)
        output_file = f"ideal-mcs-controller-{error_model}-{float(margin):.1f}-{target_bler}.dat"

        if os.path.exists(output_file):
            print(f"  Generated: {output_file}")
            return output_file
        else:
            print(f"  ERROR: Expected output file not found: {output_file}")
            return None
    except subprocess.CalledProcessError as e:
        print(f"  ERROR: Simulation failed with return code {e.returncode}")
        print(f"  stderr: {e.stderr}")
        return None


def read_data_file(filename):
    """Read SNR, distance, and MCS data from output file."""
    snr_values = []
    distance_values = []
    mcs_values = []

    try:
        with open(filename, "r") as f:
            for line in f:
                values = line.strip().split()
                if len(values) >= 3:
                    snr = float(values[0])
                    distance = float(values[1])
                    mcs = int(values[2])
                    snr_values.append(snr)
                    distance_values.append(distance)
                    mcs_values.append(mcs)
        return snr_values, distance_values, mcs_values
    except FileNotFoundError:
        print(f"ERROR: File not found: {filename}")
        return None, None, None
    except Exception as e:
        print(f"ERROR reading {filename}: {e}")
        return None, None, None


def set_combined_xlabels(ax, data_dict, ref_key, tick_fontsize):
    """Label x-axis ticks with distance and, when data is available, the corresponding SNR."""
    if ref_key not in data_dict:
        ax.set_xlabel("Distance (m)", fontsize=8)
        return
    snr_ref, distance_ref, _ = data_dict[ref_key]
    combined_labels = []
    for distance_tick in DISTANCE_TICKS:
        label = f"{int(distance_tick)}m"
        if distance_ref:
            try:
                # Find closest distance value and get corresponding SNR
                idx = min(
                    range(len(distance_ref)), key=lambda i: abs(distance_ref[i] - distance_tick)
                )
                label = f"{int(distance_tick)}m\n{snr_ref[idx]:.1f}"
            except (ValueError, IndexError):
                pass
        combined_labels.append(label)
    # Explicitly set ticks before setting labels to avoid warning
    ax.set_xticks(DISTANCE_TICKS)
    ax.set_xticklabels(combined_labels, fontsize=tick_fontsize)
    ax.set_xlabel("Distance (m) / SNR (dB)", fontsize=8)


def plot_sweep_on_axis(ax, data_dict, sweep_values, label_fmt, title, small_fonts=False):
    """Plot MCS vs distance curves for one sweep on the given axis."""
    tick_fontsize = 6 if small_fonts else 7
    legend_fontsize = 6 if small_fonts else 7
    for value in sweep_values:
        if value in data_dict:
            snr, distance, mcs = data_dict[value]
            ax.plot(
                distance, mcs, marker="o", markersize=2, label=label_fmt.format(value), linewidth=1
            )

    ax.set_ylabel("MCS Index", fontsize=8)
    ax.set_xlim(100, 1500)  # Set distance range
    ax.tick_params(axis="both", which="major", labelsize=7)
    ax.set_title(title, fontsize=7, fontweight="bold")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best", fontsize=legend_fontsize)
    ax.set_ylim(-1, 29)  # MCS range is 0-28
    set_combined_xlabels(ax, data_dict, sweep_values[0], tick_fontsize)


def sweep_title(sweep_desc, error_model):
    """Build a plot title for a sweep description and error model."""
    model = MODEL_LABELS.get(error_model, error_model)
    return f"SNR vs. MCS for different {sweep_desc} ({model} error model)"


def plot_sweep_results(data_dict, error_model, sweep_values, label_fmt, sweep_desc, suffix):
    """Create a standalone plot of MCS vs SNR for one sweep."""
    fig, ax = plt.subplots(figsize=(4, 3))
    plot_sweep_on_axis(ax, data_dict, sweep_values, label_fmt, sweep_title(sweep_desc, error_model))
    output_filename = f"ideal-mcs-controller-sweep-{error_model}-{suffix}.png"
    plt.savefig(output_filename, dpi=200, bbox_inches="tight")
    print(f"Plot saved as: {output_filename}")
    plt.close()
    return output_filename


def plot_margin_results(data_dict, error_model):
    """Create plot of MCS vs SNR for all margin values."""
    return plot_sweep_results(
        data_dict, error_model, MARGIN_VALUES, "Margin={} dB", "adaptive MCS margins", "margin"
    )


def plot_target_bler_results(data_dict, error_model):
    """Create plot of MCS vs SNR for different target BLER values."""
    return plot_sweep_results(
        data_dict,
        error_model,
        TARGET_BLER_VALUES,
        "TargetBler={}",
        "target BLER values",
        "target-bler",
    )


def plot_combined_subplots(static_margin_data, static_bler_data, epa_margin_data, epa_bler_data):
    """Create a combined figure with four subplots showing all results."""
    fig, ((ax1, ax2), (ax3, ax4)) = plt.subplots(2, 2, figsize=(10, 7))

    panels = [
        (ax1, static_margin_data, MARGIN_VALUES, "Margin={} dB", "adaptive MCS margins", "static"),
        (ax2, epa_margin_data, MARGIN_VALUES, "Margin={} dB", "adaptive MCS margins", "epa"),
        (
            ax3,
            static_bler_data,
            TARGET_BLER_VALUES,
            "TargetBler={}",
            "target BLER values",
            "static",
        ),
        (ax4, epa_bler_data, TARGET_BLER_VALUES, "TargetBler={}", "target BLER values", "epa"),
    ]
    for ax, data_dict, sweep_values, label_fmt, sweep_desc, error_model in panels:
        plot_sweep_on_axis(
            ax,
            data_dict,
            sweep_values,
            label_fmt,
            sweep_title(sweep_desc, error_model),
            small_fonts=True,
        )

    # Adjust spacing between subplots
    plt.tight_layout()

    output_filename = "ideal-mcs-controller-sweep-combined.png"
    plt.savefig(output_filename, dpi=200, bbox_inches="tight")
    print(f"\nCombined plot saved as: {output_filename}")
    plt.close()
    return output_filename


def main():
    argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    ).parse_args()

    # Store data for combined plot
    all_margin_data = {}
    all_bler_data = {}
    generated_plots = []

    # Process each error model
    for error_model in ERROR_MODELS:
        print(f"Running with error model: {error_model}")

        print(f"\n[1/4] Sweeping margin and distance for {error_model}...")
        margin_output_files = {}
        for margin in MARGIN_VALUES:
            output_file = run_simulation(margin, DEFAULT_TARGET_BLER, error_model)
            if output_file:
                margin_output_files[margin] = output_file

        if not margin_output_files:
            print(f"\nWARNING: No simulations completed successfully for {error_model}!")
        else:
            print(
                f"\nCompleted {len(margin_output_files)}/{len(MARGIN_VALUES)} simulations successfully."
            )

            # Read data files for margin sweep
            print(f"\n[2/4] Reading data and generating plot for {error_model}...")
            margin_data_dict = {}
            for margin, filename in margin_output_files.items():
                snr, distance, mcs = read_data_file(filename)
                if snr is not None and distance is not None and mcs is not None:
                    margin_data_dict[margin] = (snr, distance, mcs)
                    print(f"  Read {len(snr)} data points from {filename}")

            if not margin_data_dict:
                print(f"\nWARNING: No margin sweep data files could be read for {error_model}!")
            else:
                # Generate margin plot
                generated_plots.append(plot_margin_results(margin_data_dict, error_model))
                # Store data for combined plot
                all_margin_data[error_model] = margin_data_dict

        # ==== PART 2: Target BLER sweep with default margin ====
        print(f"\n[3/4] Sweeping target BLER and distance for {error_model}...")
        bler_output_files = {}
        for target_bler in TARGET_BLER_VALUES:
            output_file = run_simulation(DEFAULT_MARGIN, target_bler, error_model)
            if output_file:
                bler_output_files[target_bler] = output_file

        if not bler_output_files:
            print(f"\nWARNING: No simulations completed successfully for {error_model}!")
        else:
            print(
                f"\nCompleted {len(bler_output_files)}/{len(TARGET_BLER_VALUES)} simulations successfully."
            )

            # Read data files for target BLER sweep
            print(f"\n[4/4] Reading data and generating plot for {error_model}...")
            bler_data_dict = {}
            for target_bler, filename in bler_output_files.items():
                snr, distance, mcs = read_data_file(filename)
                if snr is not None and distance is not None and mcs is not None:
                    bler_data_dict[target_bler] = (snr, distance, mcs)
                    print(f"  Read {len(snr)} data points from {filename}")

            if not bler_data_dict:
                print(
                    f"\nWARNING: No target BLER sweep data files could be read for {error_model}!"
                )
            else:
                # Generate target BLER plot
                generated_plots.append(plot_target_bler_results(bler_data_dict, error_model))
                # Store data for combined plot
                all_bler_data[error_model] = bler_data_dict

    # Generate combined subplot figure if we have all necessary data
    print("\n[5/5] Generating combined subplot figure...")
    if (
        "static" in all_margin_data
        and "epa" in all_margin_data
        and "static" in all_bler_data
        and "epa" in all_bler_data
    ):
        generated_plots.append(
            plot_combined_subplots(
                all_margin_data["static"],
                all_bler_data["static"],
                all_margin_data["epa"],
                all_bler_data["epa"],
            )
        )
    else:
        print("WARNING: Not all data available for combined plot!")

    print(f"\nGenerated {len(generated_plots)} plots:")
    for filename in generated_plots:
        print(f"  {filename}")


if __name__ == "__main__":
    main()
