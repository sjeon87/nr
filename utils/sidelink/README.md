<!--
SPDX-FileCopyrightText: NIST contributions are not subject to US copyright

SPDX-License-Identifier: NIST-Software
-->

# Sidelink error model scripts

This directory contains the Python programs that maintain, validate, and
plot the NR sidelink PHY error models. The raw link-level simulation (LLS)
reference data that they operate on lives in `model/sidelink/error-model-data/`
(see the README.md there for the CSV format and the data regeneration workflow).

The validation programs form four levels of validation:

1. `plot-lls-raw-data.py` plots the LLS reference data directly (the
   ground truth).
2. `plot-lls-vs-runtime.py` (and its driver `plot-all-lls-vs-runtime.py`)
   overlays the runtime curves on the LLS data, exposing the fit
   residuals; the runtime curves are reconstructed in Python from the
   erfc parameter tables in the model source, without running ns-3.
3. `plot-all-error-models.py` queries the C++ error model API through an
   ns-3 example program, exercising the full runtime pipeline.
4. `run-error-model-sweep.py` runs full system simulations at each LLS
   SNR data point and compares the measured residual TBLER against the
   LLS recorded value, exercising the receive-path composition (blind
   retransmissions, conditional HARQ TBLER chaining, and the SCI
   decoding stages) that levels 1-3 do not reach.

Where they overlap, levels 1-3 should show the same unconditional
TBLER curves: a disagreement between the Python-reconstructed curves
(level 2) and the C++-generated curves (level 3) would indicate a bug in
the runtime implementation, while a deviation between the fitted curves
and the raw data reflects the erfc fit quality (expected within the fit
residuals, and below the fit window where the erfc extrapolates).
Level 4 additionally carries Monte Carlo noise, and its comparison is
against the joint (residual-after-numTx-transmissions) curves rather
than the per-attempt conditionals.

One deliberate deviation from the raw data spans all levels: the
runtime models discard reference points whose BLER is below their
`Threshold` attribute (default 0.01) and extrapolate log-linearly
through the tail, down to the `ExtrapolationLimit` attribute (default
1e-4), below which they return zero.  This is a design choice, not a
defect: the sub-threshold LLS points rest on few error events and
carry high relative Monte Carlo noise.  Below the threshold, the
tables are therefore not what the runtime claims, and level 4
references sub-threshold points against the C++ point query (the joint
TBLER computed through the runtime API) instead of the raw LLS value.

Two kinds of prerequisites appear below:

- *Pure Python*: needs only Python 3 with numpy/scipy/matplotlib as noted;
  no ns-3 build required.
- *Built ns-3*: needs ns-3 configured and built with examples enabled
  (`./ns3 configure --enable-examples` and `./ns3 build`), because the
  script drives one of the sidelink example programs; external plotting
  tools (gnuplot, epstopdf, pdfunite) are noted where required.

## generate-error-model-data.py

Generates the data section of a sidelink error model data header from the
per-curve LLS reference CSV files. For the EPA model, PSSCH TBLER curves
are fit offline to erfc(mu, sigma) parameters (independent per-curve
fits, log/log objective over TBLER in [0.01, 1] by default); for the
static model, all curves are emitted verbatim for runtime table
interpolation. With `--update`, the generated section is replaced in
place between the BEGIN/END GENERATED DATA markers of the data
header; otherwise it is written to stdout. The module docstring documents
how to add a new error model.

- Prerequisites: pure Python (numpy, scipy)
- Run from: anywhere (data and source paths are located relative to the
  script)
- Output: stdout, or in-place update of
  `model/sidelink/nr-sl-<model>-error-model-data.h`

## plot-lls-raw-data.py

Data-QA program: generates a multi-page PDF of the raw LLS TBLER curves
(one page per configuration, all 29 MCS per page, table data only with
no fitted curves) and then reports any configuration that fails a
TBLER-vs-MCS monotonicity check within the [0.02, 1] band. Select the
model with `--table epa` (20 pages) or `--table static` (5 pages); the
plot floor is adjustable with `--bler-min` (default 1e-4).

- Prerequisites: pure Python (numpy, matplotlib)
- Run from: anywhere (data directory is located relative to the script);
  output is written to the current working directory
- Output: `nr-sl-lls-raw-epa.pdf` or `nr-sl-lls-raw-static.pdf`, plus
  monotonicity-check findings on stdout

## plot-lls-vs-runtime.py

Plots the raw LLS reference data (markers) against the runtime model
curves for all 29 MCS of one configuration, selected with `--table`,
`--numerology`, `--numTx`, and `--rb`. For the EPA model the runtime
erfc curves are overlaid as lines; the static model interpolates the
reference data directly, so only the raw data is plotted.

- Prerequisites: pure Python (numpy, scipy, matplotlib)
- Run from: anywhere (data and source paths are located relative to the
  script); output is written to the current working directory
- Output: one PNG, e.g. `table-vs-runtime-epa-scs15-ntx1-rb10.png` or
  `table-vs-runtime-static-scs15-ntx1.png`

## plot-all-lls-vs-runtime.py

Runs plot-lls-vs-runtime.py for all 20 EPA configurations and
optionally (default on; `--no-combine` to skip) combines the 20 PNGs
into a single multi-page PDF.

- Prerequisites: pure Python (numpy, scipy, matplotlib; Pillow for the
  combined PDF)
- Run from: anywhere (the child script is located relative to this
  script); output is written to the current working directory
- Output: 20 `table-vs-runtime-epa-*.png` files and
  `nr-sl-epa-lls-vs-runtime.pdf`

## plot-all-error-models.py

Runs nr-sl-error-model-example for every configuration of the selected
error model table(s) and combines the resulting gnuplot output into a
single PDF of runtime BLER-vs-SNR curves per table: 20 EPA
configurations (numerology 0-1 x numTx 1-5 x anchor RB count), 5 static
configurations (numTx 1-5; the static model is insensitive to
numerology), 2 EPA SCI-2 configurations (numerology 0-1), and 1 static
SCI-2 configuration. Select with
`--table {epa,static,epa-sci2,static-sci2,all}` (default: all, 28 runs).

- Prerequisites: built ns-3, gnuplot, epstopdf, pdfunite
- Run from: ns-3 repo root
- Output: one `nr-sl-<table>-tbler-curves.pdf` per selected table

## run-error-model-sweep.py

Drives the `nr-sl-error-model-sweep` example program over the SNR data
points of the LLS reference curves and compares the measured system-level
residual TBLER against the LLS recorded values (validation level 4).
Select the curve set with `--model`, `--scs`, `--mcs`, and `--ntx`; the
`--settings` argument selects the SCI-2A composition of the receive path
(`single`, `double`, or `both`; see the `DisableSci2ErrorModel`
attribute of `NrSlSpectrumPhy`). A probe run discovers the actual RB
allocation and verifies the SNR calibration before the sweep; runs are
dispatched in parallel (`--jobs`). Points whose LLS BLER is below the
error model `Threshold` (0.01) are compared against the C++ point query
of `nr-sl-error-model-example` instead of the raw table (see the
discard-and-extrapolate discussion above); the `refSource` CSV column
records which reference each row used. Points that cannot be resolved
with the configured number of packets are skipped and reported. The
summary reports, per curve and setting, the mean and maximum horizontal
(dB) shift against the LLS curve (LLS-referenced points only) and the
worst per-point deviation in units of the Monte Carlo standard error.

- Prerequisites: built ns-3 with examples enabled (pure Python otherwise)
- Run from: anywhere (data paths and the ns-3 directory are located
  relative to the script; override with `--ns3-dir`)
- Output: `sweep-<model>-scs<scs>-mcs<mcs>.csv` in the current working
  directory (override with `--output`), plus a per-curve summary on
  stdout
