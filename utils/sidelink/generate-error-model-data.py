#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
#
# SPDX-License-Identifier: NIST-Software
"""Generate the data section of a sidelink error model data header.

Reads the per-curve LLS reference CSV files under
contrib/nr/model/sidelink/error-model-data/<model>/ and produces the
generated data section of the corresponding error model data header
(nr-sl-<model>-error-model-data.h, included only by the model's .cc). The
configurations (subcarrier spacing, transmission attempts, resource
blocks), the number of MCS values, and the presence of SCI-2 curves are
all discovered from the CSV filenames; per-model facts live in the
MODELS registry below.

Two PSSCH representations are supported, selected per model:

- "erfc" (EPA model): each configuration's TBLER curves are fit offline
  to TBLER = 0.5 * erfc((SNR - mu) / (sigma * sqrt(2))) over the BLER
  window [BLER_LOW, BLER_HIGH] (default [0.01, 1.0]) and emitted as
  (mu, sigma) parameter tables. SNR grids and SCI-2 BLER curves (used
  at runtime for SCI-1/SCI-2 table interpolation) are emitted verbatim.
- "verbatim" (static model): all curves (SNR, BLER, SCI-2 BLER) are
  emitted verbatim for runtime linear table interpolation; the steep
  static-channel curves are represented more accurately by direct
  interpolation than by an erfc fit.

All PSSCH curves handled here -- the CSV inputs and the emitted
tables -- are unconditional (joint) TBLERs Pr(E1, ..., En) that a
transport block fails all of the first numTx transmissions, as measured
by the LLS at equal per-transmission SNR. The conditional per-attempt
probabilities used during HARQ retransmissions at runtime
(NrSlErrorModel::GetTbler) are derived from ratios of successive
unconditional curves; no conditional curves appear in the CSV data or
in the generated tables. SCI-2 curves are per-attempt
(single-transmission) BLERs.

Fitting objective (erfc models): by default, fit log10(model) against
log10(bler) so each decade of BLER carries equal weight. Pass
--linear-fit to use plain unweighted linear least squares against BLER
instead. The default (log) fit is recommended when the window spans
more than one decade (e.g. [0.01, 1.0] = two decades), since linear-OLS
would otherwise be dominated by the upper-magnitude points.

Each curve is fit independently; no cross-MCS monotonization is applied,
so real TBLER-vs-MCS inversions in the LLS data (e.g. at the QPSK/16QAM
and 16QAM/64QAM modulation boundaries) are preserved.

With --update, the section between the BEGIN GENERATED DATA and
END GENERATED DATA markers in the model's data header is replaced in
place; otherwise the section is written to stdout.

To add a new error model (e.g. a TDL fading model): author the
nr-sl-<model>-error-model.{cc,h} sources and an
nr-sl-<model>-error-model-data.h header with the marker comments in
place of a hand-written data section, place the reference CSVs in
error-model-data/<model>/, add a MODELS entry, and run with
--model <model> --update.
"""

import argparse
import os
import re
import sys

import numpy as np
from scipy.optimize import curve_fit
from scipy.special import erfc

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.join(SCRIPT_DIR, "..", "..", "model", "sidelink")
DATA_DIR = os.path.join(MODEL_DIR, "error-model-data")

# Per-model registry: reference data subdirectory, target data header, and
# PSSCH curve representation ("erfc" or "verbatim").
MODELS = {
    "epa": {
        "data": "epa",
        "header": "nr-sl-epa-error-model-data.h",
        "pssch": "erfc",
    },
    "static": {
        "data": "static",
        "header": "nr-sl-static-error-model-data.h",
        "pssch": "verbatim",
    },
}

BEGIN_MARKER = "// BEGIN GENERATED DATA -- do not edit by hand"
END_MARKER = "// END GENERATED DATA"

BLER_LOW = 0.01
BLER_HIGH = 1

MAX_LINE = 100

# CSV kinds in emission order, with the corresponding C++ name prefix
KINDS = [("snr", "Snr"), ("bler", "Bler"), ("bler-sci-2", "BlerSci2")]

FILE_RE = re.compile(r"^(bler-sci-2|bler|snr)-(.+)-mcs-(\d+)\.csv$")


def discover(data_dir):
    """Scan a reference data directory.

    Returns {config: {kind: {mcs: path}}}, where config is the hyphenated
    configuration string (e.g. 'scs-15-ntx-1-rb-10').
    """
    found = {}
    for entry in sorted(os.listdir(data_dir)):
        match = FILE_RE.match(entry)
        if not match:
            continue
        kind, config, mcs = match.group(1), match.group(2), int(match.group(3))
        found.setdefault(config, {}).setdefault(kind, {})[mcs] = os.path.join(data_dir, entry)
    for config, kinds in found.items():
        for kind, curves in kinds.items():
            if sorted(curves) != list(range(len(curves))):
                sys.exit(f"error: non-contiguous MCS set for {kind}-{config}")
    return found


def config_sort_key(config):
    """Sort configurations by (scs, rb, ntx); absent tokens sort as 0."""
    tokens = dict(re.findall(r"([a-z]+)-(\d+)", config))
    return tuple(int(tokens.get(k, 0)) for k in ("scs", "rb", "ntx"))


def cpp_prefix(config):
    """Convert a configuration string to its C++ name infix.

    'scs-15-ntx-1-rb-10' -> 'Scs15Ntx1Rb10'
    """
    return "".join(t.capitalize() for t in config.split("-"))


def read_tokens(path):
    """Read a reference CSV as a list of verbatim value strings."""
    with open(path) as f:
        return [v.strip() for v in f.read().split(",") if v.strip()]


def erfc_model(x, mu, sigma):
    return 0.5 * erfc((x - mu) / (sigma * np.sqrt(2)))


def log_erfc_model(x, mu, sigma):
    """log10(TBLER) for log-space fitting. Clamped to avoid log(0) at high SNR."""
    val = 0.5 * erfc((x - mu) / (sigma * np.sqrt(2)))
    return np.log10(np.maximum(val, 1e-300))


def fit_erfc(snr, bler, bler_low=BLER_LOW, bler_high=BLER_HIGH, log_fit=False):
    """Fit erfc to data in [bler_low, bler_high]. Returns (mu, sigma) or None.

    If log_fit is True, fits log10(model) against log10(bler) so each decade
    of BLER carries equal weight. Otherwise fits in linear BLER space with
    unweighted least squares.
    """
    mask = (bler >= bler_low) & (bler <= bler_high) & (bler > 0)
    snr_fit = snr[mask]
    bler_fit = bler[mask]

    if len(snr_fit) < 2:
        return None

    mu0 = snr_fit[len(snr_fit) // 2]
    p0 = [mu0, 5.0]
    bounds = ([-50, 0.1], [100, 50])
    try:
        if log_fit:
            popt, _ = curve_fit(log_erfc_model, snr_fit, np.log10(bler_fit), p0=p0, bounds=bounds)
        else:
            popt, _ = curve_fit(erfc_model, snr_fit, bler_fit, p0=p0, bounds=bounds)
        return popt
    except RuntimeError:
        return None


# Adjacent-Ntx consistency check. At runtime, the conditional TBLER of a
# retransmission is formed as the quotient of the curves for n and n-1
# transmissions, clamped to at most 1. A crossing (ratio > 1) within the
# operative BLER band indicates a fitting or data problem that the runtime
# clamp would otherwise silently hide. Crossings below the band floor are
# masked by the runtime extrapolation limit, and crossings near saturation
# (above the band ceiling, where both curves approach 1) are expected from
# independently fitted or measured curves and are benign. The verbatim
# (measured) curves get a looser ratio tolerance to absorb Monte Carlo
# noise at the band floor (~5% relative at BLER 0.01 with 40,000 TBs).
CROSSING_BAND = {"erfc": (1e-4, 0.5), "verbatim": (0.01, 0.5)}
CROSSING_TOL = {"erfc": 1.01, "verbatim": 1.10}
NUM_MCS_MAX = 64  # upper bound for the per-family MCS scan


def check_ntx_crossings(configs, pssch, curve_eval, warnings):
    """Warn where adjacent-Ntx TBLER curves cross in the operative band.

    curve_eval(config, mcs, grid) returns the model TBLER curve on the SNR
    grid, or None if unavailable. Configurations are grouped into families
    differing only in their ntx token.
    """
    lo, hi = CROSSING_BAND[pssch]
    tol = CROSSING_TOL[pssch]
    grid = np.arange(-30.0, 60.0, 0.025)
    families = {}
    for config in configs:
        match = re.search(r"ntx-(\d+)", config)
        if not match:
            continue
        family = config.replace(match.group(0), "ntx-N")
        families.setdefault(family, {})[int(match.group(1))] = config
    for family in sorted(families):
        by_ntx = families[family]
        for ntx in sorted(by_ntx):
            if ntx - 1 not in by_ntx:
                continue
            for mcs in range(NUM_MCS_MAX):
                cur = curve_eval(by_ntx[ntx], mcs, grid)
                prev = curve_eval(by_ntx[ntx - 1], mcs, grid)
                if cur is None or prev is None:
                    continue
                mask = (prev >= lo) & (prev <= hi) & (cur > prev * tol)
                if mask.any():
                    ratio = (cur[mask] / prev[mask]).max()
                    warnings.append(
                        f"{by_ntx[ntx]} MCS {mcs}: TBLER exceeds the ntx-{ntx - 1} "
                        f"curve by up to {ratio:.2f}x within the operative band "
                        f"[{grid[mask][0]:.2f}, {grid[mask][-1]:.2f}] dB; the runtime "
                        f"clamp will hide this -- check the fit or reference data"
                    )


def emit_wrapped(out, opening, pieces, closing):
    """Emit 'opening', the comma-joined pieces wrapped at MAX_LINE, 'closing'."""
    out.append(opening)
    line = "   "
    for i, piece in enumerate(pieces):
        text = f" {piece}" + ("," if i < len(pieces) - 1 else "")
        if len(line) + len(text) > MAX_LINE:
            out.append(line)
            line = "   "
        line += text
    out.append(line)
    out.append(closing)


def emit_verbatim_tables(out, found, config, kinds):
    """Emit per-MCS arrays and the span aggregate for each requested kind."""
    for kind, prefix in KINDS:
        if kind not in kinds or kind not in found[config]:
            continue
        curves = found[config][kind]
        names = []
        for mcs in sorted(curves):
            name = f"{prefix}{cpp_prefix(config)}_Mcs{mcs}"
            names.append(name)
            emit_wrapped(
                out, f"static constexpr double {name}[] = {{", read_tokens(curves[mcs]), "};"
            )
        out.append("")
        emit_wrapped(
            out,
            f"static constexpr std::array<std::span<const double>, "
            f"{len(names)}> {prefix}{cpp_prefix(config)} = {{{{",
            names,
            "}};",
        )
        out.append("")


def generate(model_name, log_fit, data_root=DATA_DIR):
    model = MODELS[model_name]
    data_dir = os.path.join(data_root, model["data"])
    found = discover(data_dir)
    configs = sorted(found, key=config_sort_key)

    out = []
    out.append(BEGIN_MARKER)
    out.append("// Generated by contrib/nr/utils/sidelink/generate-error-model-data.py from")
    out.append(
        f"// the reference data in contrib/nr/model/sidelink/error-model-data/" f"{model['data']}/;"
    )
    out.append("// see the README.md there for data format and provenance. To regenerate,")
    out.append(f"// run generate-error-model-data.py --model {model_name} --update")
    out.append("// clang-format off")
    out.append("")

    failures = []
    if model["pssch"] == "verbatim":
        # All curves stored directly; interpolated at runtime.
        for config in configs:
            emit_verbatim_tables(out, found, config, kinds={"snr", "bler", "bler-sci-2"})

        def curve_eval(config, mcs, grid):
            if mcs not in found[config]["bler"]:
                return None
            snr = np.array([float(v) for v in read_tokens(found[config]["snr"][mcs])])
            bler = np.array([float(v) for v in read_tokens(found[config]["bler"][mcs])])
            return np.interp(grid, snr, bler)

        check_ntx_crossings(configs, model["pssch"], curve_eval, failures)
    else:
        # SNR grids and SCI-2 BLER tables for the configurations with SCI-2
        # data; used at runtime for SCI-1/SCI-2 table interpolation.
        for config in configs:
            if "bler-sci-2" in found[config]:
                emit_verbatim_tables(out, found, config, kinds={"snr", "bler-sci-2"})

        # erfc parameter tables for the PSSCH TBLER path
        fit_mode = "log10(model) vs log10(bler)" if log_fit else "unweighted linear least squares"
        out.append("// erfc parameters")
        out.append(f"// Fit to TBLER in [{BLER_LOW}, {BLER_HIGH}] using {fit_mode}")
        out.append("// Model: TBLER = 0.5 * erfc((SNR - mu) / (sigma * sqrt(2)))")
        out.append("")

        fitted = {}
        for config in configs:
            snr_curves = found[config]["snr"]
            bler_curves = found[config]["bler"]
            results = []
            for mcs in sorted(bler_curves):
                snr = np.array([float(v) for v in read_tokens(snr_curves[mcs])])
                bler = np.array([float(v) for v in read_tokens(bler_curves[mcs])])
                if len(snr) != len(bler):
                    failures.append(
                        f"{config} MCS {mcs}: length mismatch "
                        f"(SNR={len(snr)}, BLER={len(bler)})"
                    )
                    results.append(None)
                    continue
                params = fit_erfc(snr, bler, log_fit=log_fit)
                if params is None:
                    failures.append(f"{config} MCS {mcs}: fit failed")
                results.append(params)
                fitted.setdefault(config, {})[mcs] = params

            n_ok = sum(1 for r in results if r is not None)
            out.append(
                f"// {cpp_prefix(config)}: {n_ok}/{len(results)} " f"MCS values fit successfully"
            )
            out.append(f"static constexpr double ErfcParams{cpp_prefix(config)}[][2] = {{")
            for mcs, params in enumerate(results):
                comma = "," if mcs < len(results) - 1 else ""
                if params is not None:
                    mu, sigma = params
                    out.append(f"    {{{mu:10.4f}, {sigma:10.4f}}}{comma}  // MCS {mcs}")
                else:
                    out.append(
                        f"    {{   0.0000,    0.0000}}{comma}  " f"// MCS {mcs} -- fit failed"
                    )
            out.append("};")
            out.append("")

        def curve_eval(config, mcs, grid):
            params = fitted.get(config, {}).get(mcs)
            if params is None:
                return None
            return erfc_model(grid, *params)

        check_ntx_crossings(configs, model["pssch"], curve_eval, failures)

    out.append("// clang-format on")
    out.append(END_MARKER)
    return "\n".join(out) + "\n", failures


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--model",
        choices=sorted(MODELS),
        default="epa",
        help="Error model to generate data for (default: epa)",
    )
    parser.add_argument(
        "--linear-fit",
        action="store_true",
        help="Fit unweighted linear least squares against bler. "
        "Default is to fit log10(model) against log10(bler) "
        "so each decade of BLER carries equal weight. "
        "No effect for verbatim (non-erfc) models.",
    )
    parser.add_argument(
        "--data-dir",
        default=DATA_DIR,
        help="Path to the error-model-data directory holding the per-model "
        "reference data subdirectories (default: the in-tree "
        "contrib/nr/model/sidelink/error-model-data)",
    )
    parser.add_argument(
        "--update",
        action="store_true",
        help="Replace the generated data section of the model's "
        "data header in place instead of writing it to stdout.",
    )
    args = parser.parse_args()

    section, failures = generate(args.model, log_fit=not args.linear_fit, data_root=args.data_dir)

    for failure in failures:
        print(f"warning: {failure}", file=sys.stderr)

    if args.update:
        header_file = os.path.join(MODEL_DIR, MODELS[args.model]["header"])
        with open(header_file) as f:
            source = f.read()
        begin = source.find(BEGIN_MARKER)
        end = source.find(END_MARKER)
        if begin < 0 or end < 0:
            print(f"error: markers not found in {header_file}", file=sys.stderr)
            return 1
        end += len(END_MARKER) + 1  # include trailing newline
        with open(header_file, "w") as f:
            f.write(source[:begin] + section + source[end:])
        print(f"updated {os.path.relpath(header_file)}")
    else:
        sys.stdout.write(section)
    return 0


if __name__ == "__main__":
    sys.exit(main())
