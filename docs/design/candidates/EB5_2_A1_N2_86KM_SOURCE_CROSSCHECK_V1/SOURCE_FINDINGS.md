# BBTC EB5.2 — A1-N2 Primary-Source Consistency Findings (Research V1)

> **DRAFT, NOT AUTHORITATIVE.** This supplement to `EB5_2_A1_SOURCE_SEMANTICS_REVIEW_DRAFT_V1.md` narrows the scientific interpretation of the 86 km handoff. The previous review is not replaced or silently corrected.

## 1. Source evidence and a newly discovered exponent conflict

The 1976 report, Part 1, Section 1.3 (Table 9, printed p. 13) gives the initial upper-atmosphere number densities for N2, O, O2, Ar and He at **Z = 86 km**. Searchable renditions of Table 9 render helium as **7.5817 × 10^10 m^-3**.

**But Part 2, Table 14, printed p. 29, lists helium at 86 km as 7.58173 × 10^14 m^-3.** The same table independently prints:

- Five-species total mass density: **6.95788 × 10^-6 kg/m^3**.
- Mean molecular weight: **28.95221 kg/kmol**.
- Table 14's component species abundances match the other Table 9 figures within their printed precision.

Furthermore, the later 86 km species column in the source's tabulation is consistent with helium of order 10^14 m^-3. This is a substantial cross-check. The `10^14` interpretation reconstructs Table 14's total mass density and mean molecular weight; the `10^10` interpretation does **not** reconstruct the mean molecular weight. Accordingly, **e14 is the strong candidate for the intended model's initial helium number density**, pending visual confirmation.

**Do not state that Table 9 visibly prints `e10` or `e14` until the printed page is directly inspected.** This review compared text-extracted source copies, not verified original page pixels. We cannot know yet whether this is an OCR/transcription error, a defect printed in the original, or an alternate document-state correction.

## 2. Source values used in this exact-decimal cross-check

| Quantity | Source number |
|---|---:|
| Earth-radius constant R0 | 6,356,766 m |
| Sea-level pressure P0 | 101,325 Pa |
| Sea-level molecular temperature Tm0 | 288.15 K |
| Sea-level acceleration g0 | 9.80665 m/s^2 |
| Mean lower molar mass M0 | 28.9644 kg/kmol |
| Universal gas constant R* | 8314.32 J/(kmol K) |
| Boltzmann constant k | 1.380622 × 10^-23 J/K |
| Avogadro constant NA | 6.022169 × 10^26 kmol^-1 |
| Upper T7 at 86 km | 186.8673 K |

The lower integration uses the seven Table 4 geopotential layers and their lapse rates, the hydrostatic pressure law and molecular-scale temperature. Lower mass density is `P*M0/(Rstar*Tm)`. At 80–86 km, the proposed A1 temperature ratio is the **geometric Table 8** ratio. For direct A1 endpoint comparison, the table endpoint is treated as the nominal decimal `0.999579`, not silently substituted with the narrative's `0.9995788`.

For the five-species upper condition:

- `P = (sum n_i) * k * T7`.
- `rho = (sum n_i * M_i) / NA`.
- `M = (sum n_i * M_i) / (sum n_i)`.

Atomic-oxygen molar mass is half the source's O2 value (`31.9988 / 2 = 15.9994 kg/kmol`). Hydrogen is separately modeled and not listed as a Table 9 initial 86 km species. These exact-decimal reconstructions do not prove exact model continuity or an A2 numerical integrator.

## 3. Results: lower versus five-species upper

All numbers are computed from the printed source constants, **not measured atmospheric conditions**.

| 86-km quantity | A1 lower formula | Upper with He e10 text | Upper with He e14 (Table 14) |
|---|---:|---:|---:|
| Temperature, K | 186.867204082790 | 186.867300000000 | 186.867300000000 |
| Pressure, Pa | 0.373380461831058 | 0.373382534419679 | **0.373384490258143** |
| Density, kg/m^3 | 6.95782378133248e-6 | 6.95787479409406e-6 | **6.95787983274340e-6** |
| Mean molecular weight, kg/kmol | lower model M(86) ~28.9522 | 28.952338601266 | **28.952207911161** |

With the internally consistent Table 14 `e14` initial helium figure, the upper pressure is **10.7891 ppm** greater than the lower-model result and the upper mass density **8.0559 ppm** greater. This is a *comparison of independently printed model definitions*. It is not evidence of a C23 defect, atmospheric measurement, or accepted allowance.

The upper e14 mass density is `6.9578798327434e-6 kg/m^3`, which rounds to the printed Table 14 `6.95788e-6`. The e14 mean molar mass is `28.952207911... kg/kmol`, which rounds to the printed Table 14 `28.95221`. The e10 mean molar mass does not match the printed mean mass at that precision.

Further caution: The source's 1976 `k` and `R*/NA` are not exactly the same. Some source print values are rounded. Enforcing equality to the last ULP would confuse *source definition* with numerical implementation correctness.

## 4. Table 8 at geopotential H = 84,500 m: separate unresolved item

Searchable copies render the row `H=84500`, printed `Z=85638.4` with molecular-weight ratio `0.999679`, while an alternate reproduction gives `0.999629`. The selected **geometric-side knots** are `M/M0 = 0.999641` at `Z=85500` and `0.999579` at `Z=86000`.

The exact inverse geopotential transform gives:

`Z(H) = 6'356'766 * H / (6'356'766 - H)`.

A **proposed BBTC piecewise-linear geometric interpolation** gives approximately `0.99962384` at `H=84,500 m`, differing from *both* transcription variants. This is an internal consistency argument, **not proof** of what was originally printed or of a normative continuous interpolation method. Historical transcription and BBTC interpolation policy are separate decisions.

## 5. Recommended decisions, still awaiting acceptance

| Topic | Proposed engineering rule | Status |
|---|---|---|
| Continuous interpolation 80–86 km | Piecewise linear on the 13 geometric Table 8 knots | **Proposed** |
| Direct A1 endpoint | Permit `Z=86,000 m` for validation, using the explicitly selected Table 8 nominal value | **Proposed** |
| Combined A1+A2 ownership | A2 owns **exact native represented** `Z >= 86,000 m` | **Proposed** |
| A2 upper initial helium | Prefer source-consistent `~7.58173e14 m^-3` until checked against printed page | **Strong evidence; not visually authenticated** |
| H=84,500 m Table 8 variant | Retain variants without calling either definitive | **Image review pending** |
| Interface smoothing | Do not silently clamp, blend or force bit-exact P/T/rho equality | **Proposed** |
| V3 evaluator | Preserve `threshold_fma` unchanged for subsequent holdout | **Preferred experimental method** |
| Numerical acceptance tolerances | Continue to use screening-only V1 values | **Not accepted** |

The available PDF screenshot service returned errors during this review, so an original page-image transcription of **printed pp. 9, 13, and 29** remains outstanding. No research file should describe those particular digit/exponent issues as conclusively resolved by image inspection.

## 6. Next scientific acceptance gate

1. Obtain legible **page images** of Table 8 (printed p. 9), Table 9 (printed p. 13), and Table 14 (printed p. 29), recording provenance and edition. Confirm the ambiguous values directly.
2. Choose exact nominal Table 8 knots, interpolation semantics and endpoint precedence for A1. If changed, **regenerate the independent reference before reusing the previous ULP measurements**.
3. Choose and document A1/A2 ownership at the exact geometric 86 km input; keep the five-species and lower ideal expressions separate. Verify source-precision compatibility, not bit-equality.
4. Only then implement portable format-specific native boundary thresholds and independent holdout error/continuity qualification.

The evidence is intentionally kept separate from the authoritative design contract, `docs/design/BBTC_EXTERNAL_BALLISTICS_DESIGN_CONTRACT.md`, and the sealed EB5.1 implementation.
