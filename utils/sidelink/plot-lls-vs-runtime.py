#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
#
# SPDX-License-Identifier: NIST-Software
"""Plot raw LLS reference data (markers) vs fitted curves (lines) for all 29 MCS.

Uses a 2x2 subplot layout to reduce clutter: MCS values are distributed
across subplots by residue mod 4 (subplot 0: MCS 0,4,8,...; subplot 1:
MCS 1,5,9,...; etc.).

Usage:
    python3 plot-lls-vs-runtime.py [--table epa|static] [--numerology 0|1] [--numTx 1-5]

Examples:
    python3 plot-lls-vs-runtime.py                              # EPA, num=0, ntx=1, rb=10
    python3 plot-lls-vs-runtime.py --table epa --numTx 3 --rb 50  # EPA, num=0, ntx=3, rb=50
    python3 plot-lls-vs-runtime.py --table static --numTx 2     # Static, num=0, ntx=2
    python3 plot-lls-vs-runtime.py --numerology 1 --rb 20       # EPA, num=1, ntx=1, rb=20

For static tables, --rb is ignored (no RB dimension; only numerology 0
is available).

Raw reference data is read from the CSV files in
model/sidelink/error-model-data/. For the EPA model, the runtime erfc
curves are overlaid as solid lines. The static model interpolates the
reference data directly at runtime, so only the raw data is plotted.

This program does not build or run ns-3. The "runtime" curves are
reconstructed in Python: the erfc (mu, sigma) parameter tables are
parsed out of the error model data header
(model/sidelink/nr-sl-epa-error-model-data.h) and evaluated with
scipy's erfc, reproducing what the C++ model computes at runtime.

Both the raw reference data and the reconstructed runtime curves are
unconditional (joint) TBLERs Pr(E1, ..., En) after numTx transmissions
at equal SNR. The conditional per-attempt probabilities the simulator
applies during HARQ retransmissions (NrSlErrorModel::GetTbler) are
computed at runtime as ratios of successive unconditional curves and
are not plotted.

The reference data and source paths are located relative to this
script, so it can be run from any directory; the output PNG is written
to the current working directory. Requires: numpy, scipy, matplotlib
"""

import argparse
import os
import re
import sys

try:
    import matplotlib.pyplot as plt
except ModuleNotFoundError:
    sys.exit(
        "Error: matplotlib is required but not installed. Install with: pip install matplotlib"
    )

try:
    import numpy as np
except ModuleNotFoundError:
    sys.exit("Error: numpy is required but not installed. Install with: pip install numpy")

try:
    from scipy.special import erfc
except ModuleNotFoundError:
    sys.exit("Error: scipy is required but not installed. Install with: pip install scipy")

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "..", "model", "sidelink"))
EPA_DATA_HEADER = os.path.join(MODEL_DIR, "nr-sl-epa-error-model-data.h")
EPA_DATA_DIR = os.path.join(MODEL_DIR, "error-model-data", "epa")
STATIC_DATA_DIR = os.path.join(MODEL_DIR, "error-model-data", "static")

NUM_MCS = 29
EXTRAPOLATION_LIMIT = 0.0001


def read_csv_row(path):
    """Read a single-row comma-separated CSV file into a numpy array."""
    if not os.path.exists(path):
        return None
    with open(path) as f:
        values = [float(x) for x in f.read().strip().split(",") if x.strip()]
    return np.array(values)


def parse_erfc_params(source, table_name):
    """Extract erfc params array (29 rows of {mu, sigma})."""
    pattern = rf"static constexpr double {re.escape(table_name)}\[\]\[2\]\s*=\s*\{{([^;]+)\}};"
    match = re.search(pattern, source, re.DOTALL)
    if not match:
        return None
    data_str = match.group(1)
    data_str = re.sub(r"//.*", "", data_str)
    pairs = re.findall(r"\{([^}]+)\}", data_str)
    result = []
    for pair in pairs:
        vals = [float(x.strip()) for x in pair.split(",")]
        result.append((vals[0], vals[1]))
    return result


def erfc_tbler(snr, mu, sigma):
    """Compute TBLER = min(1, 0.5 * erfc((SNR - mu) / (sigma * sqrt(2))))."""
    return np.minimum(1.0, 0.5 * erfc((snr - mu) / (sigma * np.sqrt(2))))


def runtime_erfc(snr_array, mcs, erfc_params):
    """Compute the runtime erfc curve for a given MCS, treating values
    below the extrapolation limit as zero (as InterpolateWithErfc does)."""
    mu, sigma = erfc_params[mcs]
    result = erfc_tbler(snr_array, mu, sigma)
    result[result < EXTRAPOLATION_LIMIT] = 0.0
    return result


def plot_one_config(data_dir, config_token, erfc_params, title, outfile):
    """Generate a 2x2 subplot figure for one table configuration."""
    if not os.path.isdir(data_dir):
        sys.exit(
            f"Error: LLS data directory '{data_dir}' not found; "
            "run this script from the ns-3 repo root"
        )

    num_curves_found = 0
    cmap = plt.cm.turbo

    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    axes = axes.flatten()

    snr_plot = np.linspace(-10, 50, 2000)

    for subplot_idx in range(4):
        ax = axes[subplot_idx]
        mcs_values = list(range(subplot_idx, NUM_MCS, 4))

        ax.set_xlabel("SNR (dB)")
        ax.set_ylabel("TBLER")
        ax.set_title(f"MCS {', '.join(str(m) for m in mcs_values)}", fontsize=10)
        ax.set_yscale("log")
        ax.set_ylim(1e-4, 2)
        ax.set_xlim(-10, 50)
        ax.grid(True, which="both", alpha=0.3)

        for i, mcs in enumerate(mcs_values):
            color = cmap(i / max(len(mcs_values) - 1, 1))

            # Plot raw reference data as markers
            snr_data = read_csv_row(os.path.join(data_dir, f"snr-{config_token}-mcs-{mcs}.csv"))
            bler_data = read_csv_row(os.path.join(data_dir, f"bler-{config_token}-mcs-{mcs}.csv"))

            has_raw_data = snr_data is not None and bler_data is not None
            if has_raw_data:
                num_curves_found += 1
                mask = bler_data > 0
                ax.plot(
                    snr_data[mask],
                    bler_data[mask],
                    "o",
                    color=color,
                    markersize=3,
                    alpha=0.6,
                )
            else:
                print(f"Warning: no raw data for {config_token} MCS {mcs}", file=sys.stderr)

            # Plot runtime erfc curve as solid line (if params available)
            if erfc_params is not None:
                curve = runtime_erfc(snr_plot, mcs, erfc_params)
                curve_mask = curve > 0
                ax.plot(
                    snr_plot[curve_mask],
                    curve[curve_mask],
                    "-",
                    color=color,
                    linewidth=1.5,
                    label=f"MCS {mcs}",
                )
            elif has_raw_data:
                # No erfc params; use raw data for legend entry
                ax.plot([], [], "o", color=color, markersize=3, label=f"MCS {mcs}")

        ax.legend(fontsize=7, loc="upper right", ncol=2)

    if num_curves_found == 0:
        plt.close(fig)
        sys.exit(f"Error: no LLS reference data found for '{config_token}' in '{data_dir}'")

    subtitle = "raw data (markers)"
    if erfc_params is not None:
        subtitle += " vs erfc fit (lines)"
    fig.suptitle(f"LLS {subtitle} - {title}", fontsize=13)
    plt.tight_layout()
    fig.savefig(outfile, dpi=150, bbox_inches="tight")
    print(f"Wrote {outfile}")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(
        description="Plot LLS reference data vs runtime curves for all 29 MCS"
    )
    parser.add_argument(
        "--table",
        choices=["epa", "static"],
        default="epa",
        help="Error model table type (default: epa)",
    )
    parser.add_argument(
        "--numerology",
        type=int,
        choices=[0, 1],
        default=0,
        help="Numerology / SCS index (default: 0). Static only supports 0.",
    )
    parser.add_argument(
        "--numTx",
        type=int,
        choices=range(1, 6),
        default=1,
        metavar="1-5",
        help="Number of transmissions (default: 1)",
    )
    parser.add_argument(
        "--rb",
        type=int,
        default=None,
        help="RB anchor count (EPA only: 10 or 50 for num=0, 10 or 20 for num=1; "
        "default: 10). Ignored for static tables.",
    )
    args = parser.parse_args()

    if args.table == "static" and args.numerology != 0:
        print("Error: static tables only available for numerology 0", file=sys.stderr)
        sys.exit(1)

    # Validate / default RB selection for EPA
    if args.table == "epa":
        valid_rbs = [10, 50] if args.numerology == 0 else [10, 20]
        if args.rb is None:
            args.rb = 10
        elif args.rb not in valid_rbs:
            print(
                f"Error: --rb must be one of {valid_rbs} for numerology {args.numerology}",
                file=sys.stderr,
            )
            sys.exit(1)

    scs = 15 if args.numerology == 0 else 30

    if args.table == "static":
        # Static: no RB dimension, no erfc fit (tables interpolated at runtime)
        config_token = f"scs-{scs}-ntx-{args.numTx}"
        title = f"Static Scs{scs} Ntx{args.numTx}"
        outfile = f"table-vs-runtime-static-scs{scs}-ntx{args.numTx}.png"
        plot_one_config(STATIC_DATA_DIR, config_token, None, title, outfile)
    else:
        # EPA: single RB anchor selected by --rb
        if not os.path.exists(EPA_DATA_HEADER):
            sys.exit(
                f"Error: '{EPA_DATA_HEADER}' not found; " "run this script from the ns-3 repo root"
            )
        with open(EPA_DATA_HEADER) as f:
            source = f.read()
        erfc_table_name = f"ErfcParamsScs{scs}Ntx{args.numTx}Rb{args.rb}"
        erfc_params = parse_erfc_params(source, erfc_table_name)
        if erfc_params is None:
            print(f"Warning: erfc params '{erfc_table_name}' not found; " "plotting raw data only")
        config_token = f"scs-{scs}-ntx-{args.numTx}-rb-{args.rb}"
        title = f"EPA Scs{scs} Ntx{args.numTx} Rb{args.rb}"
        outfile = f"table-vs-runtime-epa-scs{scs}-ntx{args.numTx}-rb{args.rb}.png"
        plot_one_config(EPA_DATA_DIR, config_token, erfc_params, title, outfile)


if __name__ == "__main__":
    main()
