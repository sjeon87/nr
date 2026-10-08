#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
#
# SPDX-License-Identifier: NIST-Software
"""Generate BLER vs SNR plots for the sidelink error model configurations.

Runs nr-sl-error-model-example for each configuration of the selected
error model table(s), converts each gnuplot output eps->pdf via
epstopdf, and combines the results into one PDF per table using
pdfunite:

- epa: 20 configurations (numerology 0-1 x numTx 1-5 x anchor RB count)
  -> nr-sl-epa-tbler-curves.pdf
- static: 5 configurations (numTx 1-5; the static model is insensitive
  to numerology, so only numerology 0 is run)
  -> nr-sl-static-tbler-curves.pdf
- epa-sci2: 2 configurations (numerology 0-1; SCI-2 BLER does not vary
  with numTx or RB count) -> nr-sl-epa-sci2-tbler-curves.pdf
- static-sci2: 1 configuration -> nr-sl-static-sci2-tbler-curves.pdf

By default all four tables are plotted (28 runs); restrict with --table.

Although this program runs ns-3, the plotted PSSCH curves are the
unconditional (joint) TBLERs Pr(E1, ..., En) after numTx transmissions
(NrSlErrorModel::GetUnconditionalTbler), matching the LLS reference
curves -- not the conditional per-attempt probabilities the simulator
applies during HARQ retransmissions, which are derived from ratios of
these curves at runtime. SCI-2 curves are per-attempt
(single-transmission) BLERs.

Run from the ns-3 repo root:
    python3 contrib/nr/utils/sidelink/plot-all-error-models.py [--table TABLE]

Requires: ns-3 built with examples, gnuplot, epstopdf, pdfunite
"""

import argparse
import os
import shutil
import subprocess
import sys

TABLES = ["epa", "static", "epa-sci2", "static-sci2"]


def run(cmd, desc):
    """Run a command, printing description and aborting on failure."""
    print(f"  {desc}")
    result = subprocess.run(cmd, shell=True, capture_output=True, text=True)
    if result.returncode != 0:
        print(f"FAILED: {cmd}", file=sys.stderr)
        print(result.stderr, file=sys.stderr)
        sys.exit(1)


def table_configs(table):
    """Return the (numerology, numTx, numRb) configurations for a table."""
    configs = []
    if table == "epa":
        for num in [0, 1]:
            rb_values = [10, 50] if num == 0 else [10, 20]
            for ntx in range(1, 6):
                for rb in rb_values:
                    configs.append((num, ntx, rb))
    elif table == "static":
        # Single subchannel, numerology 0 only
        for ntx in range(1, 6):
            configs.append((0, ntx, 10))
    elif table == "epa-sci2":
        # SCI-2 BLER varies only with numerology
        configs = [(0, 1, 10), (1, 1, 10)]
    else:
        configs = [(0, 1, 10)]
    return configs


def file_prefix(table, num, ntx, rb):
    """Return the output file prefix used by nr-sl-error-model-example."""
    if table == "epa":
        return f"sl-error-model-epa-{num}-{ntx}-{rb}"
    if table == "static":
        return f"sl-error-model-static-{ntx}-{rb}"
    if table == "epa-sci2":
        return f"sl-error-model-epa-sci2-{num}"
    return "sl-error-model-static-sci2"


def plot_table(table):
    """Generate all plots for one table and combine them into a single PDF."""
    configs = table_configs(table)
    output_file = f"nr-sl-{table}-tbler-curves.pdf"
    temp_files = []  # track files to clean up

    print(f"Generating {len(configs)} {table} error model plots...")

    for num, ntx, rb in configs:
        prefix = file_prefix(table, num, ntx, rb)
        plt_file = f"{prefix}.plt"
        eps_file = f"{prefix}.eps"
        pdf_file = f"{prefix}.pdf"

        run(
            f'./ns3 run "nr-sl-error-model-example --table={table} '
            f'--numerology={num} --numTx={ntx} --numRb={rb}"',
            f"table={table} numerology={num} numTx={ntx} numRb={rb}",
        )

        run(f"gnuplot {plt_file}", f"gnuplot {plt_file}")

        if not os.path.exists(eps_file):
            print(f"ERROR: expected {eps_file} not found", file=sys.stderr)
            sys.exit(1)

        run(f"epstopdf {eps_file}", f"epstopdf {eps_file}")

        if not os.path.exists(pdf_file):
            print(f"ERROR: expected {pdf_file} not found", file=sys.stderr)
            sys.exit(1)

        temp_files.extend([plt_file, eps_file, pdf_file])

    pdf_files = [f"{file_prefix(table, num, ntx, rb)}.pdf" for num, ntx, rb in configs]

    if len(pdf_files) == 1:
        print(f"Renaming {pdf_files[0]} to {output_file}...")
        os.replace(pdf_files[0], output_file)
        temp_files.remove(pdf_files[0])
    else:
        print(f"Combining {len(pdf_files)} PDFs into {output_file}...")
        run(
            f"pdfunite {' '.join(pdf_files)} {output_file}",
            f"pdfunite -> {output_file}",
        )

    # Clean up intermediate files
    for f in temp_files:
        os.remove(f)

    print(f"Done: {output_file}")


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--table",
        choices=TABLES + ["all"],
        default="all",
        help="error model table(s) to plot (default: all)",
    )
    args = parser.parse_args()

    # Check for required external tools before doing any work
    for tool in ["gnuplot", "epstopdf", "pdfunite"]:
        if shutil.which(tool) is None:
            print(
                f"Error: '{tool}' not found in PATH. Please install it and retry.", file=sys.stderr
            )
            sys.exit(1)

    tables = TABLES if args.table == "all" else [args.table]
    for table in tables:
        plot_table(table)


if __name__ == "__main__":
    main()
