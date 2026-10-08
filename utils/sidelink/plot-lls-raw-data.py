#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
#
# SPDX-License-Identifier: NIST-Software
"""Generate a multi-page PDF of raw sidelink LLS TBLER curves and check MCS monotonicity.

One page per configuration of the selected error-model table (--table epa:
fading, 20 pages = numerology 0-1 x numTx 1-5 x anchor RB count; --table static:
AWGN, 5 pages = Scs15 x numTx 1-5). Each page differs from
plot-lls-vs-runtime.py as follows:

  1. No subplots: all 29 MCS on a single axes.
  2. No erfc() runtime curves: only the raw table data points of each MCS,
     connected by straight (linear-interpolation) segments.
  3. A 7-colour spectral cycle (red, orange, green, blue, purple, brown, black);
     marker style advances every 7 MCS so colour+marker stays distinct.
  4. y-axis (log) spans 1 down to --bler-min (default 1e-4, the floor of the
     LLS data); TBLER points below the floor are discarded.

After all pages are written, the program prints a line for every configuration
that FAILS the monotonicity check, i.e. where TBLER is NOT monotonically
non-decreasing in the MCS index within the [0.02, 1] band (a higher MCS reaching
a lower TBLER than a lower MCS at the same SNR). The check band is fixed,
independent of --bler-min, because the relative tolerance is tuned for the
sample density above 0.02. Passing configs print nothing.

All plotted curves are the unconditional (joint) TBLERs Pr(E1, ..., En) after
numTx transmissions, exactly as recorded in the LLS reference data; the
conditional per-attempt probabilities that the simulator uses during HARQ
retransmissions are derived from these at runtime and are not plotted here.

The reference data directory is located relative to this script, so it can be
run from any directory. Output PDFs are written to the current working
directory. Requires: numpy, matplotlib.
"""

import argparse
import os
import re
import sys

try:
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
except ModuleNotFoundError:
    sys.exit(
        "Error: matplotlib is required but not installed. Install with: pip install matplotlib"
    )

try:
    import numpy as np
except ModuleNotFoundError:
    sys.exit("Error: numpy is required but not installed. Install with: pip install numpy")

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_DATA_DIR = os.path.join(SCRIPT_DIR, "..", "..", "model", "sidelink", "error-model-data")

NUM_MCS = 29

TBLER_MAX = 1.0

# Default plot floor: lowest TBLER printed; points below are discarded. The
# LLS data extends down to 1e-4. Override with --bler-min (e.g. 0.01).
DEFAULT_PLOT_TBLER_MIN = 1e-4

# Monotonicity check band floor, independent of the plot floor: below 0.02 the
# raw curves are too sparsely sampled for REL_TOL to separate real inversions
# from noise.
CHECK_TBLER_MIN = 0.02

# Monotonicity tolerance: a higher MCS must dip below (1 - REL_TOL) x the lower
# MCS's TBLER at the same SNR before we count it as a real inversion. Guards
# against interpolation/quantisation noise; the known MCS 9->10 HARQ inversion
# is several dB and clears this comfortably.
REL_TOL = 0.10

# Common SNR grid (dB) used for the vertical (fixed-SNR) monotonicity check.
SNR_GRID_MIN = -10.0
SNR_GRID_MAX = 50.0
SNR_GRID_STEP = 0.1

# Spectral colour cycle (7) and marker cycle. Colour = mcs % 7 advances every
# MCS; marker = mcs // 7 advances every 7 MCS, so adjacent MCS never share both.
SPECTRAL_COLORS = ["red", "darkorange", "green", "blue", "purple", "saddlebrown", "black"]
MARKER_CYCLE = ["o", "s", "^", "D", "v"]


def load_ref_array(data_dir, array_name):
    """Load a reference curve by its legacy C++ array name.

    Maps e.g. SnrScs15Ntx1Rb10_Mcs0 to <data_dir>/snr-scs-15-ntx-1-rb-10-mcs-0.csv
    (single-row comma-separated file). Returns None if the file is absent."""
    tokens = re.findall(r"[A-Z][a-z]*|\d+", array_name)
    path = os.path.join(data_dir, "-".join(t.lower() for t in tokens) + ".csv")
    if not os.path.exists(path):
        return None
    return np.loadtxt(path, delimiter=",")


def load_mcs_curve(data_dir, table_prefix, mcs):
    """Return unclipped (snr, bler) raw points for one MCS, sorted by SNR.

    Returns (None, None) if the arrays are absent. Points are sorted by SNR so
    they connect cleanly and can be fed to np.interp."""
    snr = load_ref_array(data_dir, f"Snr{table_prefix}_Mcs{mcs}")
    bler = load_ref_array(data_dir, f"Bler{table_prefix}_Mcs{mcs}")
    if snr is None or bler is None:
        return None, None
    n = min(len(snr), len(bler))
    snr, bler = snr[:n], bler[:n]
    order = np.argsort(snr)
    return snr[order], bler[order]


def clip_band(snr, bler, bler_min):
    """Clip a curve to the [bler_min, TBLER_MAX] band; passes (None, None) through."""
    if snr is None:
        return None, None
    mask = (bler >= bler_min) & (bler <= TBLER_MAX)
    return snr[mask], bler[mask]


def check_monotonicity(bands):
    """Vertical (fixed-SNR) monotonicity check over the [CHECK_TBLER_MIN, 1] band.

    bands: dict mcs -> (snr, bler). On a common SNR grid, each MCS's raw points
    are linearly interpolated within its own SNR support. For every adjacent MCS
    pair (m, m+1), at each SNR where both are defined, TBLER should be
    non-decreasing in MCS. A violation is the higher MCS dipping below
    (1 - REL_TOL) x the lower MCS's TBLER.

    Returns a list of
    (low_mcs, high_mcs, snr_lo, snr_hi, worst_snr, low_tbler, high_tbler):
    the SNR span over which each offending adjacent pair is inverted, plus the
    single worst (largest relative drop) point within that span."""
    grid = np.arange(SNR_GRID_MIN, SNR_GRID_MAX + SNR_GRID_STEP, SNR_GRID_STEP)

    # Interpolate each MCS onto the grid; NaN outside that MCS's SNR support.
    interp = {}
    for mcs, (snr, bler) in bands.items():
        if snr is None or len(snr) < 2:
            interp[mcs] = None
            continue
        vals = np.interp(grid, snr, bler, left=np.nan, right=np.nan)
        vals[(grid < snr[0]) | (grid > snr[-1])] = np.nan
        interp[mcs] = vals

    violations = []
    for low in range(NUM_MCS - 1):
        high = low + 1
        lo, hi = interp.get(low), interp.get(high)
        if lo is None or hi is None:
            continue
        both = ~np.isnan(lo) & ~np.isnan(hi)
        if not np.any(both):
            continue
        # Inversion: higher MCS TBLER falls below (1 - REL_TOL) x lower MCS.
        inv = both & (hi < lo * (1.0 - REL_TOL))
        if not np.any(inv):
            continue
        # Report the SNR span of the inversion plus its worst (deepest) point.
        idx = np.where(inv)[0]
        worst = idx[np.argmax((lo[idx] - hi[idx]) / lo[idx])]
        violations.append(
            (low, high, grid[idx[0]], grid[idx[-1]], grid[worst], lo[worst], hi[worst])
        )
    return violations


def plot_config(data_dir, table_prefix, title, bler_min):
    """Build one figure (all 29 MCS, raw points + linear interp) and return
    (figure, bands) where bands maps mcs -> (snr, bler) clipped to the fixed
    [CHECK_TBLER_MIN, 1] band for the mono check; the plot itself is clipped
    to [bler_min, 1]."""
    fig, ax = plt.subplots(1, 1, figsize=(11, 8))
    ax.set_xlabel("SNR (dB)")
    ax.set_ylabel("TBLER")
    ax.set_title(title, fontsize=12)
    ax.set_yscale("log")
    ax.set_ylim(bler_min, TBLER_MAX)
    ax.grid(True, which="both", alpha=0.3)

    bands = {}
    for mcs in range(NUM_MCS):
        raw_snr, raw_bler = load_mcs_curve(data_dir, table_prefix, mcs)
        bands[mcs] = clip_band(raw_snr, raw_bler, CHECK_TBLER_MIN)
        snr, bler = clip_band(raw_snr, raw_bler, bler_min)
        if snr is None or len(snr) == 0:
            continue
        color = SPECTRAL_COLORS[mcs % len(SPECTRAL_COLORS)]
        marker = MARKER_CYCLE[(mcs // len(SPECTRAL_COLORS)) % len(MARKER_CYCLE)]
        ax.plot(
            snr,
            bler,
            marker=marker,
            color=color,
            markersize=4,
            linewidth=1.0,
            linestyle="-",
            alpha=0.85,
            label=f"MCS {mcs}",
        )

    ax.legend(fontsize=6, loc="center left", bbox_to_anchor=(1.01, 0.5), ncol=2)
    fig.tight_layout()
    return fig, bands


def main():
    parser = argparse.ArgumentParser(
        description="Generate a multi-page PDF binder of raw sidelink LLS TBLER "
        "curves and check MCS monotonicity"
    )
    parser.add_argument(
        "--table",
        choices=["epa", "static"],
        default="epa",
        help="Error model table: 'epa' (fading, 20 pages: num 0-1 x ntx 1-5 x "
        "RB anchor) or 'static' (AWGN, 5 pages: Scs15 x ntx 1-5) (default: epa)",
    )
    parser.add_argument(
        "--data-dir",
        default=DEFAULT_DATA_DIR,
        help="Path to the error-model-data directory (default: %(default)s)",
    )
    parser.add_argument(
        "--bler-min",
        type=float,
        default=DEFAULT_PLOT_TBLER_MIN,
        help="Lowest TBLER plotted (y-axis floor); points below are discarded. "
        "E.g. 0.01 to focus on the [0.01, 1] band (default: %(default)g)",
    )
    args = parser.parse_args()

    data_dir = os.path.join(args.data_dir, args.table)

    # Build (table_prefix, label, title) for each page of the selected table.
    configs = []
    if args.table == "epa":
        for num in [0, 1]:
            rb_values = [10, 50] if num == 0 else [10, 20]
            scs = 15 if num == 0 else 30
            for ntx in range(1, 6):
                for rb in rb_values:
                    configs.append(
                        (
                            f"Scs{scs}Ntx{ntx}Rb{rb}",
                            f"epa-scs{scs}-ntx{ntx}-rb{rb}",
                            f"EPA raw LLS TBLER (linear interp) - scs{scs} ntx{ntx} rb{rb}",
                        )
                    )
        output_pdf = "nr-sl-lls-raw-epa.pdf"
    else:
        # Static: AWGN, Scs15 only, no RB dimension.
        for ntx in range(1, 6):
            configs.append(
                (
                    f"Scs15Ntx{ntx}",
                    f"static-scs15-ntx{ntx}",
                    f"Static (AWGN) raw LLS TBLER (linear interp) - scs15 ntx{ntx}",
                )
            )
        output_pdf = "nr-sl-lls-raw-static.pdf"

    failures = []
    with PdfPages(output_pdf) as pdf:
        for table_prefix, label, title in configs:
            fig, bands = plot_config(data_dir, table_prefix, title, args.bler_min)
            pdf.savefig(fig)
            plt.close(fig)

            violations = check_monotonicity(bands)
            if violations:
                failures.append((label, violations))

    print(f"Wrote {output_pdf} ({len(configs)} pages)")

    if failures:
        print()
        for label, violations in failures:
            print(f"{label} failed")
            for low, high, snr_lo, snr_hi, snr_w, lo_t, hi_t in violations:
                print(
                    f"    MCS {low}->{high}: inverted over {snr_lo:.1f}-{snr_hi:.1f} dB "
                    f"(worst {snr_w:.1f} dB, TBLER {lo_t:.3g} -> {hi_t:.3g})"
                )


if __name__ == "__main__":
    main()
