#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
#
# SPDX-License-Identifier: NIST-Software
"""Drive nr-sl-error-model-sweep over the SNR points of the LLS reference data.

This is the system-composition ("level 4") stage of the error model
validation: for each SNR data point of a link-level simulation (LLS)
reference curve, it runs the ns-3 example program
`examples/sidelink/nr-sl-error-model-sweep.cc` at exactly that SNR and
compares the measured residual TBLER of the system simulation against the
LLS recorded value.  Unlike the lower validation levels (see README.md),
this exercises the full receive path: blind retransmissions, the
conditional HARQ TBLER composition, and the SCI decoding stages.

The `--settings` argument controls the SCI-2A error composition of the
receive path (the `DisableSci2ErrorModel` attribute of NrSlSpectrumPhy):
`double` evaluates the SCI-2A stage explicitly in addition to the data
TBLER curves that already embed SCI-2A failures, `single` disables the
explicit stage, and `both` (default) runs both for comparison.

Before the sweep, a short probe run discovers the actual RB allocation
(the transport block may not fit in one subchannel at low MCS) and
verifies that the achieved SINR matches the target, so that every sweep
run lands exactly on an LLS grid point; any residual calibration offset
is measured and applied automatically.  For the EPA model, the LLS
reference files are selected to match the probed RB allocation (e.g.,
`rb-20` files for a 20 RB allocation); the sweep is aborted if no
reference data exists at that allocation.

The error models discard reference points whose BLER is below their
`Threshold` attribute (default 0.01) and extrapolate log-linearly
through the tail, so below that value the runtime intentionally
deviates from the raw LLS tables.  SNR points whose LLS BLER is below
the threshold are therefore compared against the C++ point query of
`nr-sl-error-model-example` (the joint TBLER claimed by the runtime
API) instead of the raw table; the `refSource` CSV column records
which reference each row used, and the horizontal shift (an LLS-curve
metric) is not computed for model-referenced points.

SNR points are skipped when the reference BLER (LLS or model) is
saturated (above `--max-bler`) or too small to resolve with the
configured number of packets (fewer than `--min-expected-failures`
expected failures); skipped points are reported.  The number of
packets per point is `--num-packets-base` divided by the number of
transmissions, matching the LLS campaign convention (40000/numTx
transport blocks per SNR point).

Each ns-3 run is an independent process, and runs are dispatched in
parallel (`--jobs`).  ns-3 must already be built with examples enabled
(`./ns3 configure --enable-examples && ./ns3 build`); the runs use
`--no-build`.

Results are written to a CSV file (one row per run) with the LLS BLER,
the reference BLER actually compared against (`refBler`/`refSource`),
the Monte Carlo standard error, and the horizontal shift in dB (the SNR
at which the LLS curve reaches the measured TBLER, minus the achieved
SNR; the natural error metric on a waterfall curve).  A per-curve
summary is printed at the end.  Expected deviations at a grid
point are (1) Monte Carlo noise and, (2) for the EPA model only, the
erfc fit residual; see the example program documentation.

Usage:
    python3 run-error-model-sweep.py [--model static|epa] [--scs 15|30]
        [--mcs M] [--ntx 1 2 ...] [--settings both|single|double] ...

Examples:
    # The SCI-2A single-vs-double-count comparison (static, MCS 0):
    python3 run-error-model-sweep.py --model static --mcs 0 --ntx 2 3 4 5

    # One EPA curve, single-count only, quick look with fewer packets:
    python3 run-error-model-sweep.py --model epa --scs 30 --mcs 0 --ntx 1 \\
        --settings single --num-packets-base 4000

The reference data paths are located relative to this script, so it can
be run from any directory; the results CSV is written to the current
working directory unless --output is given.  Requires: Python 3 only.
"""

import argparse
import csv
import math
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.normpath(
    os.path.join(SCRIPT_DIR, "..", "..", "model", "sidelink", "error-model-data")
)
NS3_DIR_DEFAULT = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "..", "..", ".."))

OUTPUT_FIELDS = [
    "errorModel",
    "mcs",
    "numTx",
    "numerology",
    "disableSci2",
    "targetSnrDb",
    "achievedSinrDb",
    "tbSize",
    "numRbs",
    "txPkts",
    "rxPkts",
    "txPssch",
    "rxEvals",
    "measuredTbler",
]
CSV_FIELDS = OUTPUT_FIELDS + ["llsBler", "refBler", "refSource", "mcSigma", "shiftDb"]

# Matches the Threshold attribute default of the error models: reference
# points below this BLER are discarded by the runtime and replaced by
# log-linear extrapolation, so the raw table is not what the runtime
# claims there (see the module docstring)
MODEL_THRESHOLD = 0.01


def read_csv_row(path):
    """Read a single-row comma-separated CSV file into a list of floats."""
    if not os.path.exists(path):
        return None
    with open(path) as f:
        return [float(x) for x in f.read().strip().split(",") if x.strip()]


def lls_file(kind, model, scs, ntx, rb, mcs):
    """Return the path of an LLS reference file ('snr' or 'bler')."""
    if model == "static":
        name = f"{kind}-scs-{scs}-ntx-{ntx}-mcs-{mcs}.csv"
    else:
        name = f"{kind}-scs-{scs}-ntx-{ntx}-rb-{rb}-mcs-{mcs}.csv"
    return os.path.join(DATA_DIR, model, name)


def run_sweep(
    ns3_dir,
    snr_db,
    mcs,
    num_tx,
    numerology,
    model,
    disable_sci2,
    num_packets,
    occupied_rbs,
    snr_offset_db,
    rng_run,
):
    """Run one ns-3 sweep point and return the parsed output as a dict.

    Returns None (after printing diagnostics) if the run fails.
    """
    prog_args = [
        f"--snrDb={snr_db}",
        f"--mcs={mcs}",
        f"--numTx={num_tx}",
        f"--numerology={numerology}",
        f"--errorModel={model}",
        f"--disableSci2ErrorModel={'true' if disable_sci2 else 'false'}",
        f"--numPackets={num_packets}",
        f"--occupiedRbs={occupied_rbs}",
        f"--snrOffsetDb={snr_offset_db}",
        f"--RngRun={rng_run}",
    ]
    cmd = ["./ns3", "run", "--no-build", "nr-sl-error-model-sweep", "--"] + prog_args
    result = subprocess.run(cmd, cwd=ns3_dir, capture_output=True, text=True)
    if result.returncode != 0:
        print(f"Error: run failed for snrDb={snr_db}: {result.stderr.strip()}", file=sys.stderr)
        return None
    for line in result.stderr.splitlines():
        if line.strip():
            print(f"[snrDb={snr_db}] {line.strip()}", file=sys.stderr)
    lines = [ln for ln in result.stdout.splitlines() if ln.strip()]
    if not lines:
        print(f"Error: no output for snrDb={snr_db}", file=sys.stderr)
        return None
    fields = lines[-1].split()
    if len(fields) != len(OUTPUT_FIELDS):
        print(f"Error: unexpected output for snrDb={snr_db}: {lines[-1]}", file=sys.stderr)
        return None
    row = dict(zip(OUTPUT_FIELDS, fields))
    for key in ("targetSnrDb", "achievedSinrDb", "measuredTbler"):
        row[key] = float(row[key])
    for key in (
        "mcs",
        "numTx",
        "numerology",
        "disableSci2",
        "tbSize",
        "numRbs",
        "txPkts",
        "rxPkts",
        "txPssch",
        "rxEvals",
    ):
        row[key] = int(row[key])
    return row


def query_model_bler(ns3_dir, model, mcs, numerology, ntx, num_rb, snr_db):
    """Query the C++ error model for the joint TBLER at one SNR point.

    Runs the point-query mode of nr-sl-error-model-example and returns
    the unconditional (joint) TBLER after ntx transmissions, or None
    (after printing diagnostics) if the run fails.
    """
    prog_args = [
        f"--table={model}",
        f"--mcs={mcs}",
        f"--numerology={numerology}",
        f"--numTx={ntx}",
        f"--numRb={num_rb}",
        f"--snrDb={snr_db}",
    ]
    cmd = ["./ns3", "run", "--no-build", "nr-sl-error-model-example", "--"] + prog_args
    result = subprocess.run(cmd, cwd=ns3_dir, capture_output=True, text=True)
    if result.returncode != 0:
        print(
            f"Error: model query failed for snrDb={snr_db}: {result.stderr.strip()}",
            file=sys.stderr,
        )
        return None
    lines = [ln for ln in result.stdout.splitlines() if ln.strip() and not ln.startswith("#")]
    if not lines or len(lines[-1].split()) < 7:
        print(f"Error: unexpected model query output for snrDb={snr_db}", file=sys.stderr)
        return None
    return float(lines[-1].split()[6])


def horizontal_shift(snr, bler, measured_tbler, achieved_snr):
    """Return the shift (dB) between the LLS curve and a measured point.

    Interpolates the SNR at which the LLS curve reaches the measured TBLER
    (log-linear in BLER) and subtracts it from the achieved SNR.  A
    positive value means the measurement is pessimistic (the system needs
    that much more SNR than the LLS to reach the same TBLER).  If the
    curve crosses the measured TBLER more than once (Monte Carlo wiggle),
    the crossing nearest the achieved SNR is used.  Returns NaN if the
    measured TBLER is outside the range of the curve.
    """
    if measured_tbler <= 0:
        return math.nan
    crossings = []
    for i in range(len(snr) - 1):
        lo, hi = bler[i], bler[i + 1]
        if lo == hi or min(lo, hi) <= 0:
            continue
        if (lo - measured_tbler) * (hi - measured_tbler) > 0:
            continue
        frac = (math.log10(measured_tbler) - math.log10(lo)) / (math.log10(hi) - math.log10(lo))
        crossings.append(snr[i] + frac * (snr[i + 1] - snr[i]))
    if not crossings:
        return math.nan
    snr_at_tbler = min(crossings, key=lambda s: abs(s - achieved_snr))
    return achieved_snr - snr_at_tbler


def probe(args, snr_db, occupied_rbs):
    """Run a short probe and return (numRbs, achievedSinrDb) or exit on failure."""
    row = run_sweep(
        args.ns3_dir,
        snr_db,
        args.mcs,
        1,
        args.numerology,
        args.model,
        True,
        args.probe_packets,
        occupied_rbs,
        0.0,
        args.rng_run_base,
    )
    if row is None or row["numRbs"] == 0:
        sys.exit("Error: probe run failed (is ns-3 built with examples enabled?)")
    return row["numRbs"], row["achievedSinrDb"]


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--model", choices=["static", "epa"], default="static")
    parser.add_argument(
        "--scs",
        type=int,
        choices=[15, 30],
        default=15,
        help="Subcarrier spacing (static data exists only for 15)",
    )
    parser.add_argument("--mcs", type=int, default=0)
    parser.add_argument(
        "--ntx",
        type=int,
        nargs="+",
        default=[1, 2, 3, 4, 5],
        help="Numbers of transmissions to sweep",
    )
    parser.add_argument(
        "--settings",
        choices=["both", "single", "double"],
        default="both",
        help="SCI-2A composition: single (DisableSci2ErrorModel=true), " "double (false), or both",
    )
    parser.add_argument(
        "--num-packets-base",
        type=int,
        default=40000,
        help="Packets per point = base / numTx (LLS campaign convention)",
    )
    parser.add_argument(
        "--min-expected-failures",
        type=float,
        default=10,
        help="Skip points where the reference BLER * numPackets is below this",
    )
    parser.add_argument(
        "--max-bler",
        type=float,
        default=0.95,
        help="Skip points where llsBler exceeds this (the curve is "
        "saturated and the shift metric is meaningless)",
    )
    parser.add_argument(
        "--occupied-rbs",
        type=int,
        default=0,
        help="RB allocation override (0 = discover via probe run)",
    )
    parser.add_argument(
        "--snr-offset-db",
        type=float,
        default=0.0,
        help="Calibration offset override, added to the probed residual",
    )
    parser.add_argument(
        "--probe-packets", type=int, default=200, help="Packets used for the probe run"
    )
    parser.add_argument(
        "--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2), help="Concurrent ns-3 runs"
    )
    parser.add_argument(
        "--rng-run-base", type=int, default=1, help="RngRun of the first run; increments per run"
    )
    parser.add_argument(
        "--ns3-dir", default=NS3_DIR_DEFAULT, help="ns-3 top-level directory (containing ./ns3)"
    )
    parser.add_argument(
        "--output",
        default=None,
        help="Results CSV path (default: sweep-<model>-scs<scs>-mcs<mcs>.csv)",
    )
    args = parser.parse_args()

    args.numerology = 0 if args.scs == 15 else 1
    settings = {"both": [False, True], "single": [True], "double": [False]}[args.settings]
    output = args.output or f"sweep-{args.model}-scs{args.scs}-mcs{args.mcs}.csv"

    # Load the reference curves for all requested ntx, at a provisional RB
    # allocation of one subchannel (10 RBs); re-resolved after the probe for EPA
    def load_curves(rb):
        curves = {}
        for ntx in args.ntx:
            snr = read_csv_row(lls_file("snr", args.model, args.scs, ntx, rb, args.mcs))
            bler = read_csv_row(lls_file("bler", args.model, args.scs, ntx, rb, args.mcs))
            if snr is None or bler is None:
                sys.exit(
                    f"Error: no LLS reference data for {args.model} scs-{args.scs} "
                    f"ntx-{ntx} rb-{rb} mcs-{args.mcs} in {DATA_DIR}"
                )
            if len(snr) != len(bler):
                sys.exit(f"Error: snr/bler length mismatch for ntx-{ntx}")
            curves[ntx] = (snr, bler)
        return curves

    curves = load_curves(10)

    # Probe: discover the RB allocation, then verify the calibration at the
    # corrected allocation.  The probe SNR is the median grid point of the
    # first curve (its exact value is immaterial).
    first_snr = curves[args.ntx[0]][0]
    probe_snr = first_snr[len(first_snr) // 2]
    if args.occupied_rbs:
        occupied_rbs = args.occupied_rbs
    else:
        occupied_rbs, _ = probe(args, probe_snr, 10)
        print(f"Probe: RB allocation is {occupied_rbs}")
    _, achieved = probe(args, probe_snr, occupied_rbs)
    residual = probe_snr - achieved
    snr_offset_db = args.snr_offset_db
    if abs(residual) > 0.005:
        snr_offset_db += residual
        print(f"Probe: applying residual calibration offset {residual:+.4f} dB")
    else:
        print(f"Probe: achieved SINR {achieved} dB matches target {probe_snr} dB")

    # For the EPA model the reference curves are per-RB-allocation; re-resolve
    # against the probed allocation (aborts if no such reference data exists).
    # The static model tables are allocation-blind and have no RB dimension.
    if args.model == "epa" and occupied_rbs != 10:
        print(f"EPA reference data re-resolved for rb-{occupied_rbs}")
        curves = load_curves(occupied_rbs)

    # Build the work list, applying the point-selection floor.  Points
    # whose LLS BLER is below the model threshold are referenced against
    # the C++ point query instead of the raw table (the runtime discards
    # sub-threshold table points and extrapolates); the static model is
    # allocation-blind, so its point query uses the default RB count
    query_rbs = 10 if args.model == "static" else occupied_rbs
    work = []
    rng_run = args.rng_run_base
    for ntx in args.ntx:
        snr, bler = curves[ntx]
        num_packets = args.num_packets_base // ntx
        skipped = []
        model_referenced = []
        for point_snr, point_bler in zip(snr, bler):
            if point_bler > args.max_bler:
                skipped.append(point_snr)
                continue
            ref_bler = point_bler
            ref_source = "lls"
            if point_bler < MODEL_THRESHOLD:
                ref_bler = query_model_bler(
                    args.ns3_dir,
                    args.model,
                    args.mcs,
                    args.numerology,
                    ntx,
                    query_rbs,
                    point_snr,
                )
                if ref_bler is None:
                    skipped.append(point_snr)
                    continue
                ref_source = "model"
                model_referenced.append(point_snr)
            if ref_bler * num_packets < args.min_expected_failures:
                skipped.append(point_snr)
                continue
            for disable_sci2 in settings:
                rng_run += 1
                work.append(
                    (
                        ntx,
                        point_snr,
                        point_bler,
                        ref_bler,
                        ref_source,
                        disable_sci2,
                        num_packets,
                        rng_run,
                    )
                )
        if model_referenced:
            print(
                f"ntx-{ntx}: {len(model_referenced)} points below the model "
                f"threshold {MODEL_THRESHOLD} referenced against the C++ point "
                f"query: " + ", ".join(f"{s:g}" for s in model_referenced)
            )
        if skipped:
            print(
                f"ntx-{ntx}: skipping {len(skipped)} of {len(snr)} points "
                f"(BLER above {args.max_bler}, below the "
                f"{args.min_expected_failures}-failure resolution floor at "
                f"{num_packets} packets, or failed model query): "
                + ", ".join(f"{s:g}" for s in skipped)
            )

    print(f"Dispatching {len(work)} runs ({args.jobs} concurrent) to {output}")

    def do_run(item):
        ntx, point_snr, point_bler, ref_bler, ref_source, disable_sci2, num_packets, run_id = item
        row = run_sweep(
            args.ns3_dir,
            point_snr,
            args.mcs,
            ntx,
            args.numerology,
            args.model,
            disable_sci2,
            num_packets,
            occupied_rbs,
            snr_offset_db,
            run_id,
        )
        if row is None:
            return None
        row["llsBler"] = point_bler
        row["refBler"] = ref_bler
        row["refSource"] = ref_source
        row["mcSigma"] = math.sqrt(ref_bler * (1 - ref_bler) / num_packets)
        # The horizontal shift is a raw-LLS-curve metric; it is not
        # meaningful where the runtime intentionally departs from that
        # curve (model-referenced points)
        if ref_source == "lls":
            snr, bler = curves[ntx]
            row["shiftDb"] = horizontal_shift(
                snr, bler, row["measuredTbler"], row["achievedSinrDb"]
            )
        else:
            row["shiftDb"] = math.nan
        dev = (row["measuredTbler"] - ref_bler) / row["mcSigma"]
        shift_str = ""
        if not math.isnan(row["shiftDb"]):
            shift_str = f", shift {row['shiftDb']:+.3f} dB"
        shortfall = ""
        expected_tx = row["txPkts"] * ntx
        if row["txPssch"] != expected_tx:
            shortfall = f" [txPssch {row['txPssch']}/{expected_tx}]"
        print(
            f"{args.model} ntx={ntx} {'single' if disable_sci2 else 'double'} "
            f"snr={point_snr:g}: tbler={row['measuredTbler']:.6f} "
            f"({ref_source} {ref_bler:g}, {dev:+.1f} sigma{shift_str})"
            f"{shortfall}"
        )
        return row

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        results = [r for r in pool.map(do_run, work) if r is not None]

    with open(output, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        writer.writeheader()
        writer.writerows(results)
    failed = len(work) - len(results)
    if failed:
        print(f"Warning: {failed} of {len(work)} runs failed", file=sys.stderr)

    # Per-curve summary
    print(
        f"\nSummary ({args.model} scs-{args.scs} mcs-{args.mcs}, "
        f"shift > 0 means pessimistic vs LLS):"
    )
    for ntx in args.ntx:
        for disable_sci2 in settings:
            rows = [
                r for r in results if r["numTx"] == ntx and r["disableSci2"] == int(disable_sci2)
            ]
            if not rows:
                continue
            shifts = [r["shiftDb"] for r in rows if not math.isnan(r["shiftDb"])]
            devs = [abs(r["measuredTbler"] - r["refBler"]) / r["mcSigma"] for r in rows]
            num_model = sum(1 for r in rows if r["refSource"] == "model")
            label = "single" if disable_sci2 else "double"
            model_str = f" ({num_model} model-referenced)" if num_model else ""
            if shifts:
                print(
                    f"  ntx-{ntx} {label}: {len(rows)} points{model_str}, "
                    f"mean shift {sum(shifts) / len(shifts):+.3f} dB, "
                    f"max |shift| {max(abs(s) for s in shifts):.3f} dB, "
                    f"worst deviation {max(devs):.1f} sigma"
                )
            else:
                print(f"  ntx-{ntx} {label}: {len(rows)} points{model_str}, no resolvable shifts")


if __name__ == "__main__":
    main()
