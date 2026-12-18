# A1 source and uncertainty ledger (candidate, 2026-12-16)

## Primary definition: U.S. Standard Atmosphere, 1976

- NOAA / NASA / USAF, *U.S. Standard Atmosphere, 1976*.
  Report identifiers **NASA-TM-X-74335** and **NOAA-S/T-76-1562**.
  NASA document record: https://ntrs.nasa.gov/citations/19770009539
- Complete NASA download link:
  https://ntrs.nasa.gov/api/citations/19770009539/downloads/19770009539.pdf
- Accessible textual reproduction of the document (secondary hosting of the
  *primary publication*):
  https://www.digitaldutch.com/atmoscalc/US_Standard_Atmosphere_1976.pdf

| Evidence | Source location | Code use | Status |
|---|---|---|---|
| historical `g0`, `R*`, `M0`, `T0`, `P0`, `gamma`, effective radius | Part 1, Table 2, surrounding narrative | `generate_oracle.py` constants | Source text checked; exact PDF typography needs final scan check |
| geometric/geopotential transform | Part 1, Eqs. (18), (19) | both transform functions | Corroborated mathematically |
| seven geopotential layer bases and gradients | Part 1, Table 4 | `GEOPOTENTIAL_LAYERS` | Checked against source text and ITU |
| pressure gradient/isothermal equations | Part 1, Eqs. (33a,b) | recursive base pressure and sampling | Equation structure checked |
| `Tm` and kinetic `T` | Part 1, Eq. (22) | `T_kinetic = Tm * ratio` | Checked |
| 13 geometric molecular-weight ratio knots 80–86 km | Part 1, Table 8 **right-hand geometric columns** | `MOLECULAR_WEIGHT_GEOMETRIC_KNOTS` | Checked against extracted source values; scanned-page spot-check still desirable |
| mass density | Part 1, Eq. (42) | `P*M0/(R*Tm)` | Checked |
| formal sound speed | Part 1, Eq. (50) | `sqrt(gamma*R*Tm/M0)` | Checked; applicability limited |

### Typographical and rounding caveats

1. The machine-extracted version of source Table 2 displays an implausible
   negative power of ten for `R*`. The surrounding narrative resolves the
   historically adopted `R* = 8314.32 J/(kmol*K)`; **a visual scan check is
   still required before contract acceptance**.
2. A machine-extracted Table 8 geopotential-side row near `H=84500 m`
   reports `0.999679`, suspicious against neighboring ratios. This package
   does **not use** that side of the table; it only uses the listed **geometric**
   right-hand knots.
3. The source explicitly acknowledges its original tables failed to
   consistently include the **80–86 km molecular-weight correction** in
   certain printed properties. Therefore, a strict published-table match for
   kinetic temperature in that interval is not a valid requirement.
4. The lower endpoint is `Z=86000 m` geometric and gives
   `H ≈ 84852.045845 m` geopotential; Table 4 prints a rounded
   terminal `H=84852.0 m`.
5. The upper segment defines an independent 86 km kinetic temperature of
   `186.8673 K`. Lower `Tm * 0.999579` yields about `186.867204 K`. They
   agree at the source precision expected from Table 8 but not bit-for-bit.
6. Historical USSA76 constants do not purport to be the current best
   fundamental constants. Preserve them to reproduce a historical reference.

## Independent published *rounded* cross-checks

- Ralph Carmichael, *Table of the U.S. Standard Atmosphere 1976*, PDAS,
  https://www.pdas.com/bigtables.html — Table 1, columns geometric altitude,
  pressure, density, formal sound speed, and its published temperature column.
- Six curated rows at 0, 10, 20, 50, 80, 85 km are recorded in
  `published_crosschecks.csv`.
- Values are rounded to their printed significant digits. Tolerance in our
  **cross-check of the independent published table only** is ≤ 2 units in the
  last printed place. The 85 km PDAS temperature is molecular-scale / historical
  uncorrected T, not the correct USSA76 kinetic temperature after the Table 8
  correction. Do not use it as kinetic temperature test data.

## Corroborating reference, not interchangeable output definition

- ITU-R P.835-7 (08/2024), reference atmospheres:
  https://www.itu.int/rec/R-REC-P.835-7-202408-I/en
- Annex 1 provides the geometric-geopotential transform, seven-layer lower
  temperature/pressure reference, and related equations. ITU uses rounded
  coefficients and distinct atmospheric purposes. It corroborates the basic
  reference structure; it does **not replace USSA76** for exact USSA76 outputs.

## Provenance and license check

The USSA76 publication is marked as a U.S. Government work, public use
permitted in NASA's NTRS metadata. This candidate reproduces short numerical
constants and hand-entered scientific table values and independently writes
its equations; it does **not copy third-party software implementation code**.
BBTC itself is governed by the **BBTC Source-Available License v1.0**
(`LICENSE.md` in its repository), not BSD.

## Remaining scientific/engineering acceptance issues

- Verify the *scanned original* when accessible, especially Table 2 typography
  and the suspicious Table 8 left-column entry. No accepted 'correction' to the
  original printed table is asserted by this package.
- Check exact boundary values against original Part 4 tables, with careful
  molecular-scale vs kinetic distinction and source rounding.
- Freeze a 86 km upper/lower handoff rule; this package does not implement
  upper-atmosphere species or the 86–1000 km model.
- Freeze `float`/`double`/`long double` numerical tolerances and `nextafter*`
  boundary tests in an independently reviewed C verification proposal.
- Confirm generated source and data packaging remain compatible with the
  project's custom source-available license prior to importing any additional
  datasets or empirical model components.
