#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
#
# SPDX-License-Identifier: NIST-Software
"""Generate plot-lls-vs-runtime.py plots for all 20 EPA configurations.

Calls plot-lls-vs-runtime.py for each combination of numerology (0-1),
numTx (1-5), and anchor RB count. Optionally combines the 20 PNGs into a
single multi-page PDF suitable for printing and binding.

The child script is located relative to this script, so it can be run
from any directory; output files are written to the current working
directory.

Neither this program nor plot-lls-vs-runtime.py builds or runs ns-3;
the runtime curves are reconstructed by parsing the erfc parameter
tables from the error model source file. All plotted curves are
unconditional (joint) TBLERs after numTx transmissions, not the
conditional per-attempt probabilities used at runtime during HARQ
(see plot-lls-vs-runtime.py for details on both points).

Requires: matplotlib, numpy, scipy (for plot-lls-vs-runtime.py),
plus Pillow (PIL) for the combined PDF output: pip install Pillow.
"""

import argparse
import os
import subprocess
import sys

try:
    from PIL import Image
except ImportError:
    Image = None

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PLOT_SCRIPT = os.path.join(SCRIPT_DIR, "plot-lls-vs-runtime.py")
OUTPUT_PDF = "nr-sl-epa-lls-vs-runtime.pdf"


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--no-combine",
        action="store_true",
        help="Skip combining PNGs into a single PDF; leave individual PNGs.",
    )
    parser.add_argument(
        "--clean-png",
        action="store_true",
        help="Delete the per-config PNGs after combining into the PDF.",
    )
    args = parser.parse_args()

    # All 20 EPA configurations: (numerology, numTx, numRb)
    configs = []
    for num in [0, 1]:
        rb_values = [10, 50] if num == 0 else [10, 20]
        for ntx in range(1, 6):
            for rb in rb_values:
                configs.append((num, ntx, rb))

    print(f"Generating {len(configs)} plots from {os.path.basename(PLOT_SCRIPT)}...")

    png_files = []
    for num, ntx, rb in configs:
        scs = 15 if num == 0 else 30
        png_file = f"table-vs-runtime-epa-scs{scs}-ntx{ntx}-rb{rb}.png"
        print(f"  numerology={num} ntx={ntx} rb={rb}")
        result = subprocess.run(
            [
                sys.executable,
                PLOT_SCRIPT,
                "--table",
                "epa",
                "--numerology",
                str(num),
                "--numTx",
                str(ntx),
                "--rb",
                str(rb),
            ],
            capture_output=True,
            text=True,
        )
        if result.returncode != 0:
            print(f"FAILED: numerology={num} ntx={ntx} rb={rb}", file=sys.stderr)
            print(result.stderr, file=sys.stderr)
            sys.exit(1)
        if not os.path.exists(png_file):
            print(f"ERROR: expected {png_file} not found", file=sys.stderr)
            sys.exit(1)
        png_files.append(png_file)

    if args.no_combine:
        print(f"Wrote {len(png_files)} PNG files.")
        return

    if Image is None:
        print("Error: Pillow is required to combine PNGs into a PDF.", file=sys.stderr)
        print("Install with: pip install Pillow", file=sys.stderr)
        print("Or rerun with --no-combine to keep individual PNGs.", file=sys.stderr)
        sys.exit(1)

    print(f"Combining {len(png_files)} PNGs into {OUTPUT_PDF}...")
    images = [Image.open(f).convert("RGB") for f in png_files]
    images[0].save(OUTPUT_PDF, save_all=True, append_images=images[1:])

    if args.clean_png:
        for f in png_files:
            os.remove(f)

    print(f"Done: {OUTPUT_PDF}")


if __name__ == "__main__":
    main()
