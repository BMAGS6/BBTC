# BBTC EB5.2 — A1-N2 Scientific Source and Model Semantics Review (Draft V1)

> **RESEARCH DRAFT — NOT ACCEPTED.** This is a source-traceability and design-decision record, not an authoritative scientific correction, production patch, or accepted contract. It does not modify EB5.1 or the V3 experimental evaluator. Source-review baseline: `5ed0765b99ae8bb3e835f244a0416be25fcb4728` on `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
>
> This record narrows three unresolved A1 issues: the 80–86 km molar-mass interpolation, conflicting Table 8 transcriptions, and exact geometric-86-km interface semantics. It must be reconciled with the existing `EB5_2_A1_NUMERICAL_ACCEPTANCE_DRAFT_V1.md` before either becomes normative.

## 1. Source register and verification level

**Primary:** NOAA/NASA/USAF, *U.S. Standard Atmosphere, 1976*, NASA-TM-X-74335 / NOAA-S/T-76-1562, sections 1.2.4–1.2.6 and 1.3.1, original printed pp. 9–12, especially Table 8 and Equations (18), (22), (23), (25), (33a)–(33c). NASA catalog: <https://ntrs.nasa.gov/citations/19770009539>. Searchable copy: <https://www.ngdc.noaa.gov/stp/space-weather/online-publications/miscellaneous/us-standard-atmosphere-1976/us-standard-atmosphere_st76-1562_noaa.pdf>.

**Cross-check:** An additional copy of the same 1976 publication is available at <https://www.digitaldutch.com/atmoscalc/US_Standard_Atmosphere_1976.pdf>. These are copies/transcriptions of one source, not independent scientific models.

**Discrepant reproduction:** A separate copy hosted by ICTP <https://indico.ictp.it/event/a02120/contribution/18/material/0/0.pdf> transcribes one relevant Table 8 value differently. Do not treat its different value as proof of a correction without inspecting page images and edition provenance.

**Verification limit:** This draft checked searchable document contents and independently recomputed mathematical relationships. The 84,500-m geopotential row **has not been conclusively resolved from an authoritative image-level proof**. A text extraction and an alternate transcription can both be wrong. The final acceptance gate requires a visual review of the original printed page, recording image provenance, page number, and transcription.

## 2. Molecular-weight ratio: what USSA76 actually establishes

Section 1.2.4 states that the molar-mass profile was arbitrarily chosen to make a smooth change between 80 and 86 km geometric altitude, using values **initially selected at 0.5-km geometric-altitude spacing**. The geopotential-grid ratios were interpolated from those selected values. The text also explicitly warns that the published lower table-generation software did not fully include the subsequent correction, producing possible small discrepancies in some tabulated properties near 86 km.

**This is not the same as mandating a unique continuous interpolating function for every possible geometric input.** In particular, the source does not explicitly prescribe BBTC's arbitrary-point piecewise-linear interpolant. Any such interpolation must be declared a BBTC modeling extension and tested separately from the printed knots.

### 2.1 Geometric-side Table 8 knots (ratio `M/M0`)

The 13 originally selected geometric-grid values in the searchable 1976 publication are:

| Geometric `Z` (m) | Source printed ratio | Geometric `Z` (m) | Source printed ratio |
|---:|---:|---:|---:|
| 80,000 | 1.000000 | 83,500 | 0.999829 |
| 80,500 | 0.999996 | 84,000 | 0.999786 |
| 81,000 | 0.999989 | 84,500 | 0.999741 |
| 81,500 | 0.999971 | 85,000 | 0.999694 |
| 82,000 | 0.999941 | 85,500 | 0.999641 |
| 82,500 | 0.999909 | 86,000 | 0.999579 |
| 83,000 | 0.999870 | — | — |

These numbers are **rounded historical tabulations**, not exact claims about atmospheric molecular mass. They should be treated as exact *decimal inputs to a defined BBTC tabulated model* only after that modeling policy is approved. The text also uses an 86-km ratio **0.9995788**, with finer precision than the 6-decimal Table 8 display; do not silently conflate the two values.

### 2.2 Proposed BBTC interpolation policy — decision pending

For `80'000 <= Z <= 86'000 m`, use continuous, piecewise-linear interpolation **on the geometric `Z` grid**, with all 13 printed geometric knots preserved exactly in the intended ideal mathematical model. For `0 <= Z < 80'000 m`, set `M/M0 = 1`. Endpoints are inclusive for the *standalone A1 research evaluator*.

Benefits: simple, reproducible, positive and nonincreasing ratio, no overshoot between knots, all printed geometric knots exactly reproduced as nominal decimal data. Drawback: the first derivative is generally discontinuous at knots, and the source's requested qualitative smoothness is not a proof that this is the only or physically intended continuous interpolant. This is a **proposal**, not a representation that the 1976 authors prescribed linear interpolation.

**Open precision policy:** decide explicitly whether to use the six-decimal geometric knot `0.999579` at 86 km or give the upper-definition precision `0.9995788` precedence in a separate endpoint correction/handshake rule. Do not modify only the last knot without retesting the final segment, continuity and error oracle.

## 3. Suspicious left-side Table 8 row — do not silently repair

For geopotential `H = 84,500 m`, the searchable 1976 copies list:

| `H` (m) | Corresponding `Z` (m), printed | Searchable 1976 `M/M0` | Alternate ICTP transcription | Disposition |
|---:|---:|---:|---:|---|
| 84,000 | 85,124.8 | 0.999681 | 0.999681 | Neighbor reference |
| **84,500** | **85,638.4** | **0.999679** | **0.999629** | **UNRESOLVED — requires page-image review** |
| Geometric 85,500 | Geopotential 84,365.2 | 0.999641 | 0.999641 | Nearby geometric-grid source knot |
| Geometric 86,000 | Geopotential 84,852.0 | 0.999579 | 0.999579 | Endpoint knot |

A value of `0.999679` at `Z ≈ 85,638.4 m` is nearly unchanged from `H = 84,000 m` and conflicts with the smooth decrease suggested by the nearby geometric-grid values. A **hypothetical** linear interpolation between the geometric 85,500/86,000-m knots at printed `Z = 85,638.4 m` gives `0.9996238384`, which is nearer `0.999629`. This is an *engineering consistency check only*, **not proof** that the published original must read `0.999629`; the unspecified interpolating function and historical transcription matter.

**Required resolution:** visually inspect the printed original(s); record whether the print actually contains `0.999679`, `0.999629`, or something else. If printed `0.999679` is a source typo, retain it in the historical transcription and put any BBTC correction in an explicitly separate model rule; never edit the archived evidence into a false quotation. Until resolved, the **geometric-grid knots** remain the clean reference basis for the interpolation decision.

## 4. 86-km boundary: sources, arithmetic and model ownership

The lower-region geopotential transform is

`H(Z) = R0*Z/(R0+Z)`, with `R0 = 6'356'766 m` (USSA76 Eq. 18).

At *exact geometric* `Z = 86'000 m` this yields, from independent high-precision decimal arithmetic:

- `H = 84'852.045844905743899... m`, **not** exactly the source's printed/rounded `84'852.0 m`.
- Final lower-layer molecular-scale temperature, applying `214.65 K` at `H=71,000 m` and lapse `-0.002 K/m`: `Tm = 186.9459083101885... K`.
- Applying the 6-decimal geometric-side Table 8 endpoint `0.999579`: `Tkin = 186.8672040827899... K`.
- Applying the finer-precision source narrative ratio `0.9995788`: `Tkin = 186.8671666936083... K`.
- The upper-region temperature model explicitly defines `T(86 km) = 186.8673 K` and `T(Z)=186.8673 K` from 86 to 91 km (USSA76 Eq. 25).

The ~`0.000096 K` difference between the nominal lower tabular-ratio calculation and the upper definition is a **model/source-precision question**, not evidence of faulty native C rounding. The alternate source narrative ratio also does not eliminate the mismatch when combined with the specified lower model and exact geometric altitude.

**Proposed ownership (not accepted):**

- A1 standalone evaluation can compute the lower reference at `0 <= Z <= 86'000 m`, including its endpoint for testing and comparison.
- The eventual combined A1+A2 dispatcher assigns `Z >= 86'000 m` to A2. A2 owns the *public combined* value at exactly 86 km; A1 owns `Z < 86'000 m`.
- Preserve the reference's **unsmoothed** definitions initially. Do not blend pressure, temperature or density across the interface without an explicit separate physical modeling contract. A2 must initialize pressure and species densities using its original source initial conditions and report any finite reference mismatch.
- Continuity and expected jumps must be reported with source-precision allowances, **not** bit-exact forced equality. The 86-km tie-break must be defined in terms of the **exact represented native input** for all supported float families.

## 5. Consequences for native numerical qualification

The current V3 stress oracle uses the piecewise-linear geometric ratio. Its strong numerical error results prove behavior **against that provisional mathematical model**, not that the interpolation itself is uniquely established by the source. Before formal approval:

1. Approve a precise Table 8 interpolation + endpoint-precision policy (or change the model and regenerate its oracle consistently).
2. Resolve the geopotential 84,500-m row transcription without silently rewriting evidence.
3. Verify the 86-km handoff against actual upper-species initial conditions, not just a rounded kinetic-temperature number.
4. Keep exact-input layer thresholds, FMA local offset and source-constant provenance; do not change the evaluator merely to hide a primary-model discrepancy.
5. Add fresh source-consistency tests at every geometric knot and the two adjacent native values, plus explicit 80-km and 86-km sided limits.
6. Re-run independent numerical holdouts and portability tests *after* the model definition is frozen; only then consider the proposed family/output ULP screening targets for contract acceptance.

## 6. Proposed review decisions

| Item | Recommendation | Approval status |
|---|---|---|
| Preferred native evaluator | V3 `threshold_fma` | Preferred for qualification; **not accepted** |
| Table 8 continuous interpolant | Piecewise linear in **geometric** altitude between source knots | **Proposed** |
| Six-decimal vs finer-precision endpoint ratio | Keep both source values visible; resolve normative precedence | **Open** |
| H=84,500 m printed ratio | Retain conflicting citations, require image-level inspection | **Open** |
| Exact geometric 86 km combined ownership | A2 on `Z >= 86'000 m`; A1 standalone endpoint remains callable | **Proposed** |
| 86-km smoothing | None by default; source-model mismatch explicitly reported | **Proposed** |
| ULP and relative error limits | Draft V1 holdout targets remain screening-only | **Open** |
| Master contract / EB5.1 | No change | **Protected** |

## 7. Immediate next checkpoint

Commit this as an **unaccepted scientific-review draft** only after user review and SHA-256 verification. Do not append it to the authoritative design contract yet. After that, perform the image-level Table 8 verification, select the interpolation/endpoint policy, and document the actual A1/A2 species initialization conditions. Only then resume portable implementation and holdout qualification.

*Reproducibility note:* numerical values were computed with Python `decimal` from the displayed historical constants. They are mathematical cross-checks, not new atmospheric observations and not a claim of correct rounding for native C types.
