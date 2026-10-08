<!--
SPDX-FileCopyrightText: NIST contributions are not subject to US copyright

SPDX-License-Identifier: NIST-Software
-->

# Sidelink error model reference data

This directory is for the storage of link-level simulation (LLS) reference curves
for the NR sidelink error models, that can be extracted from (and used to regenerate)
the data tables in `nr-sl-epa-error-model-data.h` and `nr-sl-static-error-model-data.h`.
The source data is from the NIST New Radio Sidelink Link Level Simulator;
see "Link-to-System Mapping for 5G NR Sidelink System Simulations",
IEEE WFPST 2025.

The source data is not archived in this Git repository.  It will be posted
at a future date as a publicly retrievable NIST data object, and the
URL will be listed here at that time.

## Layout

- `epa/` -- EPA fading channel curves (`nr-sl-epa-error-model-data.h`)
- `static/` -- static (AWGN) channel curves (`nr-sl-static-error-model-data.h`)

## File format

Each file is a single-row comma-separated list of values, matching the
native NIST LLS output format. Files come in per-curve sets sharing one
SNR grid:

- `snr-<config>-mcs-<m>.csv` -- SNR sample points (dB)
- `bler-<config>-mcs-<m>.csv` -- PSSCH transport block error rate at
  those SNR points
- `bler-sci-2-<config>-mcs-<m>.csv` -- SCI format 2-A block error rate
  at those SNR points (present only for the ntx-1 rb-10 configurations,
  which the runtime SCI-1/SCI-2 decoding path uses)

`<config>` encodes subcarrier spacing, number of HARQ transmission
attempts, and resource blocks, e.g. `scs-15-ntx-2-rb-50`. The static
model configurations carry no rb token. A `bler` or `bler-sci-2` file
must have the same number of values as the `snr` file of its
configuration and MCS.

The static (AWGN) dataset covers only SCS 15 and a single
allocation size (5 configurations: ntx 1-5). Other numerologies and
subchannel sizes are not included because prior experimentation showed
that AWGN link performance is effectively invariant to subcarrier spacing
and subchannel size.  Instead, the single set of tables can serve both
SCS 15 and SCS 30, and also larger subchannel sizes. This differs from
the EPA fading dataset, where performance depends on both.

The two models also use the data differently, by design. The static error
model interpolates the tables directly at runtime: the static (AWGN) curves
are steep (median 0.39 dB, maximum 0.88 dB per decade of TBLER) relative to
the 0.2 dB SNR sampling grid, which bounds the table-interpolation error
below 0.05 dB, while an erfc fit of the same curves deviates from the data
by up to 0.13 dB. The EPA model, however, uses erfc (mu, sigma) fits
generated offline from these files: the fading channel curves are wide (sigma
of 2-9 dB), coarsely sampled relative to their width, and carry visible
Monte Carlo noise, so the parametric fit smooths the noise and provides
better behaved extrapolation.

Values 1 and 0 at the beginning and end of the BLER files are correct:
1 means every transport block failed at that SNR; 0 means no errors were
observed.

The BLER values for multi-transmission configurations (ntx >= 2) are
unconditional error probabilities: the LLS transmits every transport
block ntx times and counts a failure only when none of the decoding
attempts succeeds, so the ntx-n curve gives the joint probability that
all n attempts fail. At runtime, `GetTbler()` returns the error
probability of the current decoding attempt conditioned on the previous
failed attempts, formed as the quotient of the curves for n and n-1
transmissions; see the "Sidelink error model" section of the module
documentation.

## Regeneration

The data sections of the error model data headers (between the
`BEGIN GENERATED DATA` and `END GENERATED DATA` markers) are generated
from this directory by `contrib/nr/utils/sidelink/generate-error-model-data.py`:

```shell
./generate-error-model-data.py --model epa --update
./generate-error-model-data.py --model static --update
```

Upon changes to files in this directory, rerun the generator; otherwise they
will not take effect. For the EPA model the PSSCH curves are fit to erfc
(mu, sigma) parameters; for the static model all curves are copied
verbatim for runtime table interpolation. To add a new error model, see
the docstring of `generate-error-model-data.py` (author the data header
with the marker comments, add the CSVs under a new subdirectory here, and add
an entry to the script's MODELS registry).

The full validation workflow after refreshing data in this directory is:

1. Rerun the generator with `--update` (its adjacent-Ntx crossing check
   runs at this point and warns if a curve for n transmissions exceeds
   the curve for n-1 transmissions in the model's operative BLER range).
2. Run `./test.py -s nr-sl-error-model` from the ns-3 root; the
   alignment tests re-pin the generated tables and will flag any
   mismatch between the CSV data and the generated `.cc` sections.
3. Visually inspect the result with the plotting scripts in
   `contrib/nr/utils/sidelink/` (see the README.md there for the
   raw-data, fit-vs-data, and C++-API levels of validation).
