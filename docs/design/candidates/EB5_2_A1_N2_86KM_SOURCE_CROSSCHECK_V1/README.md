# BBTC EB5.2 — A1-N2 86 km Source Cross-Check V1

> **UNACCEPTED RESEARCH EVIDENCE.** This source-side report is independent of all native C23 evaluators. It does **not** certify A1, A2, scientific interpolation, a source transcription, continuity, or an error bound. It does not modify any production file or the sealed EB5.1 environment.

## Purpose

Independently recompute both sides of the **86,000 m geometric** USSA76 transition from **printed** lower constants, Table 9's initial number densities, and Part 2 Table 14's independent mixture data. This cross-check found a meaningful **helium exponent ambiguity** in searchable copies and shows how it changes the inferred boundary data. It also retains the previously discovered Table 8 geopotential row discrepancy rather than silently rewriting historical values.

## Primary source

NOAA/NASA/USAF, *U.S. Standard Atmosphere, 1976* (NASA-TM-X-74335 / NOAA-S/T-76-1562):

- Part 1, printed pp. 2–3: adopted constants and text correcting/clarifying the value of `R*`.
- Part 1, printed p. 9: Section 1.2.4 and Table 8 geometric/geopotential molecular-weight ratios.
- Part 1, printed pp. 10–13: molecular-scale temperature, upper-temperature Eq. (25) and Table 9 initial species densities.
- Part 2, printed p. 29: Table 14, species number density, total mass density and mean molecular weight at 86 km.
- Part 1, Table 4: seven lower layers and gradients.

Source URLs (reproductions of one source, not independent models):

- <https://ntrs.nasa.gov/citations/19770009539>
- <https://www.ngdc.noaa.gov/stp/space-weather/online-publications/miscellaneous/us-standard-atmosphere-1976/us-standard-atmosphere_st76-1562_noaa.pdf>
- <https://www.digitaldutch.com/atmoscalc/US_Standard_Atmosphere_1976.pdf>

The source-image verification remains **OPEN**. Searchable text extraction disagrees among sources, and direct PDF page screenshots were unavailable during creation of this report. Do not claim to have conclusively read the printed superscript of Table 9, or the disputed digit in Table 8.

## Contents

- `SOURCE_FINDINGS.md`: documented source provenance, numerical findings and unresolved decisions.
- `verify_crosscheck.py`: pure Python `decimal`, high-precision hydrostatic lower integration, exact-geometric 84.5 km row arithmetic, and two helium scenarios.
- `test_crosscheck.py`: reference-text consistency assertions; explicitly *not* source-image authentication.
- `crosscheck_results.csv`: 32 numeric comparison records, generated deterministically.
- `SHA256SUMS`: hashes for documentation and executable source, deliberately excluding the reproducible report.

## Verify (from this directory)

```sh
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 verify_crosscheck.py --verify
PYTHONDONTWRITEBYTECODE=1 python3 test_crosscheck.py
```

`--verify` is **read-only** and requires an exact byte match for `crosscheck_results.csv`. `--write` is available to deliberately regenerate the CSV; avoid using it during a repository verification run.

## Important interpretation

1. The value `He = 7.5817 × 10^10 m^-3` appears in searchable renderings of **Part 1 Table 9**.
2. **Part 2 Table 14** lists `He = 7.58173 × 10^14 m^-3` at 86 km. It also prints the mixture's `M = 28.95221 kg/kmol` and `rho = 6.95788 × 10^-6 kg/m^3`.
3. The `10^14` interpretation reconstructs both aggregate values to the printed precision; `10^10` does not reconstruct the printed mean molecular weight. This is compelling internal consistency evidence, **not a verified historical image transcription**.
4. The 86 km upper calculation uses the five species tabulated as A2 initial conditions. Atomic hydrogen has its own high-altitude anchor and is not supplied as an initial 86 km Table 9 number. This is explicitly a **five-species boundary comparison**, not a proof of a complete upper-atmosphere solution over the whole domain.
5. The reference constants `R*` and `k*N_A` are historically defined to slightly different values. Do not silently replace the former with the latter in a numerical oracle: the 1976 text itself notes their inconsistency.
6. The differences from A1 lower values are source-definition/printed-precision comparisons, not floating-point errors, physical measurements, or a justification for numerical clamping.

## Repository integration

Intended destination:

`docs/design/candidates/EB5_2_A1_N2_86KM_SOURCE_CROSSCHECK_V1/`

Do not modify `docs/design/BBTC_EXTERNAL_BALLISTICS_DESIGN_CONTRACT.md`, the EB5.1 seal, or any V3 source. A2 ownership and a final Table 8 interpolation policy remain proposed, not accepted.
