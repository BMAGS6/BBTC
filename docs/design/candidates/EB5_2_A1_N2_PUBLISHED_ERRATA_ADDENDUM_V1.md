# BBTC EB5.2 — A1-N2 Published Source-Errata Evidence Addendum V1

> **RESEARCH EVIDENCE — NOT AN ACCEPTED DESIGN CONTRACT.** Prepared 2026-12-20. This document augments, but does **not** rewrite or replace, the committed `EB5_2_A1_N2_86KM_SOURCE_CROSSCHECK_V1/` and `EB5_2_A1_SOURCE_SEMANTICS_REVIEW_DRAFT_V1.md` files. Original V3 source, reports, and error measurements are unchanged. No scientific interpolation policy, production tolerance, or 86-km ownership rule is accepted by this addendum.

## 1. Record identifiers and source hierarchy

- BBTC research baseline checked: `fafcba63606b8e524d4f54a451fbac6af27e5833` on branch `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
- **Primary original publication:** COESA / NOAA / NASA / USAF, *U.S. Standard Atmosphere, 1976*, NOAA-S/T-76-1562 / NASA-TM-X-74335 (1976), especially original printed pp. 9, 11, 13, 29, and Appendix A.
  - <https://ntrs.nasa.gov/citations/19770009539>
  - <https://www.ngdc.noaa.gov/stp/space-weather/online-publications/miscellaneous/us-standard-atmosphere-1976/us-standard-atmosphere_st76-1562_noaa.pdf>
- **Later published aerospace source reporting corrections:** American Institute of Aeronautics and Astronautics, *Guide to Reference and Standard Atmosphere Models*, **AIAA G-003C-2010**, Section 13.2.7, printed p. 29.
  - <https://spacewx.com/wp-content/uploads/2022/11/AIAA_G-003C_2010.pdf#page=40>
- **Other reproduction of the 1976 publication:**
  - <https://www.digitaldutch.com/atmoscalc/US_Standard_Atmosphere_1976.pdf>

**Evidence classification:** The AIAA publication is a later, named and traceable *secondary technical source*. Its errata list is published evidence of errors in the earlier report; it is not a claim that we visually examined the original printed pages or obtained an original COESA errata slip. The NOAA and Digital Dutch documents are reproductions of **the same** 1976 report, not two independent atmospheric models.

## 2. Helium initial number density at 86 km: documented correction

The original 1976 publication's **Table 9**, printed p. 13, has been extracted in some searchable renditions as:

`n(He)_7 = 7.5817 × 10^10 m^-3`.

AIAA G-003C-2010, Section 13.2.7, explicitly lists a correction of **the Table 9 helium exponent and significant figures**:

`n(He)_7 = 7.581730 × 10^14 m^-3` (not `7.5817 × 10^10 m^-3`).

This agrees with the original 1976 report's **Table 14**, printed p. 29, which lists `7.58173 × 10^14 m^-3`, and its Appendix A **Table 26**, which gives `0.0000075817 × 10^20 m^-3`.

The existing committed `verify_crosscheck.py` independently establishes that using the `10^14` interpretation reproduces the reported five-species mean molecular weight and mass density at 86 km, while the `10^10` interpretation does not reproduce the reported mean molecular weight at its printed precision.

**Updated disposition:** `10^14` is now **supported by explicit published AIAA correction plus independent internal consistency**. Future A2 design should use this corrected value as the sourced candidate, rather than retaining both exponents as equally plausible. The original 1976 Table 9 page-image transcription remains a separate open verification task; no one should claim it has been visually authenticated here.

### Related reported issue on original printed p. 67

AIAA G-003C-2010, Section 13.2.7, also notes that between 80 and 86 km the original p. 67 material treats `T = T_M` rather than applying Table 8's correction. This corroborates the 1976 report's own Section 1.2.4 warning that some tabulations were generated without the late molecular-mass adjustment. It reinforces the distinction between **defining equations with their stated correction** and **historical tabular values that may not reflect it**.

This is an identified source/table inconsistency, **not** authorization to silently repair old tables or redefine the A1 model. An eventual user guide should state how BBTC handles this discrepancy.

## 3. Table 8 at geopotential H = 84,500 m: unresolved original row

Two searchable reproductions of the 1976 report present the left-side Table 8 record as:

- `H = 84,500 m` (geopotential),
- `Z = 85,638.4 m` (geometric, printed),
- `M/M_0 = 0.999679`.

The prior A1 source review also reported an alternate `0.999629` transcription. These are **observed transcriptions**, not an adjudicated original printed value or a valid corrected value.

The `0.999679` entry is anomalous: the preceding `H = 84,000 m` entry is `0.999681`, while the geometric-side knots at `Z = 85,500 m` and `86,000 m` are `0.999641` and `0.999579`. Using the proposed (not yet adopted) **piecewise-linear interpolation in geometric altitude** at the exact inverse-geopotential location gives approximately `0.99962384`, which is not identical to either transcription. That calculation is a *mathematical comparison under the BBTC interpolation proposal*, **not proof of the original 1976 intended row**.

**Disposition:** retain the conflicting transcriptions and do not use the anomalous H=84,500 m row as an authoritative oracle. Authenticate original printed p. 9 through a high-resolution page image and record any official or later published correction separately. The accepted **geometric** 13-knot interpolation rule remains a decision for BBTC, not a universal inference from this one questionable row.

## 4. 86 km interface: separate model, source and arithmetic discrepancies

The previous exact-decimal cross-check reports, using its explicitly selected 1976 rounded constants and `He = 7.58173 × 10^14 m^-3`:

| Quantity | Lower A1 endpoint | Upper five-species initial condition |
|---|---:|---:|
| Kinetic temperature | 186.867204082790 K | 186.867300000000 K |
| Pressure | 0.373380461831058 Pa | 0.373384490258143 Pa |
| Mass density | 6.95782378133248 × 10^-6 kg/m^3 | 6.95787983274340 × 10^-6 kg/m^3 |

Upper relative to lower: pressure `+10.789067713 ppm`; mass density `+8.055882512 ppm`.

The lower temperature uses the nominal **six-decimal** geometric Table 8 endpoint `M/M_0 = 0.999579`; the narrative upper temperature is `186.8673 K`, with a more precise narrative molecular-mass ratio of `0.9995788` also appearing in the original report. These distinct printed precision choices **must not be confused with a V3 floating-point implementation defect**.

Recommended *proposal only*: direct A1 validation permits the exact native `Z = 86'000 m` endpoint, while a combined dispatcher selects A2 for `Z >= 86'000 m` using the exact represented native input. Do not silently average, blend, clamp, or demand bitwise identity of independent source-derived A1/A2 endpoints. Choose the source-number precedence and explicit interface behavior in the final contract.

## 5. What the evidence changes (and does not change)

1. **Changes the research assessment:** helium's corrected `10^14` exponent is explicitly corroborated by a later published AIAA source, and Table 14 / Appendix A provide independent numerical consistency checks within the original publication.
2. **Does not change V3:** no evaluator source, thresholds, interpolation routine, oracle CSV, or numerical tolerance is altered here.
3. **Does not resolve the Table 8 H=84,500 m row:** extracted renderings conflict with the intended smooth trend, and neither alternate transcription is authenticated by page-image examination.
4. **Does not close A1-N2:** BBTC must still adopt (or reject) its proposed geometric-knot interpolation, define source-number precision precedence at 86 km, and approve combined A1/A2 boundary ownership.
5. **Does not certify A2:** upper-atmosphere species transport, boundary initialization and other A2 physical requirements still need implementation and validation.

## 6. Proposed immediate action and acceptance gates

- Preserve this addendum as a new **unaccepted** candidate, keeping the previously committed historical source cross-check unchanged.
- Obtain a legible image of original printed Table 8 (p. 9); record edition, source URL, page location and exact digits. If image retrieval remains unavailable, leave original printed value unresolved and do not make a claim of visual confirmation.
- Formally record A1's geometric 80–86 km interpolation rule and the 86 km source-precision policy as **BBTC modeling decisions**. Keep the original figures and corrected figures distinguishable in public scientific documentation.
- Conduct portability and independent holdout qualification **only after** a coherent oracle based on the adopted semantics is frozen. Recompute any dependent reference vectors if the mathematical model changes.
- Promote accepted scientific rules into the EB5.2 design contract **only upon approval**. Preserve the EB5.1 seal and BBTC's source-available licensing.

## 7. Documentation audience and durable traceability

- **Research evidence:** conflicting historical renderings, AIAA correction, source URLs, equations and exact-decimal reconciliation (this file and prior candidate directory).
- **Normative developer contract:** adopted constants, interpolation, exact input semantics, precision/ABI limits, domain/status behavior and testable tolerances; only after formal acceptance.
- **C23 Doxygen:** distinguish molecular-scale versus kinetic temperature, source-number precedence, native-precision FMA calculation, and the 86 km handoff without overstating the physical model.
- **User-facing model guide:** explain that USSA76 is an idealized *reference* atmosphere; document which printed-data corrections BBTC uses, how the 80–86 km region works, and why independently defined A1/A2 endpoints may differ at the source's stated precision.

## 8. Source-access limitation

The web PDF page-screenshot service returned errors when asked to render the source PDFs. The evidence above is based on accessible text extraction of named documents and mathematical cross-checks, **not direct inspection of original printed pixels**. This limitation remains explicit and must be revisited rather than erased in later documentation.
