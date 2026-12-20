# BBTC EB5.2 — A1-N2D Scientific Model Decisions (Draft V1)

> **PROPOSED DESIGN DECISIONS — NOT ACCEPTED OR NORMATIVE.** Prepared 2026-12-20. This file is a review and approval worksheet, **not** a replacement for scientific evidence, a production implementation, the sealed EB5.1 contract, or the authoritative BBTC external-ballistics design contract. Its purpose is to resolve the scientific model's meaning before numerical holdout qualification.
>
> **Baseline:** `091446c9256b9e6ee66e10dcc95b803afe6880cf` on `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
>
> **Milestone nomenclature:** This document is **A1-N2D** (the decision subgate of A1-N2 source/semantic closure). The earlier `EB5_2_A1_NUMERICAL_ACCEPTANCE_DRAFT_V1.md` reserves **A1-N3** for *portable threshold design*. Do not silently reuse that label for this document.

## 1. Scope and evidence hierarchy

This record governs the **proposed ideal mathematical definition** of BBTC's **dry U.S. Standard Atmosphere, 1976 (USSA76) lower-region reference model**, for a direct geometric-altitude input in metres over `0 <= z <= 86'000 m`, and its proposed interface to an eventual A2 upper-region model. It does not approve an A2 implementation, real-time meteorological validity, humidity, trajectory behavior, or measured atmospheric accuracy.

Evidence classes must remain distinguishable:

1. **Historical-source statement:** Directly attributed to the 1976 USSA76 publication; printed significant digits and documented inconsistencies are retained as such.
2. **Published correction:** A separately cited, later aerospace source reports errata in the earlier publication; retain both the original evidence and the correction's provenance.
3. **BBTC-selected mathematical convention:** A reproducible, explicitly selected behavior where the historical source does not uniquely prescribe a calculation for every real-valued input.
4. **Derived mathematical consequence:** An exact-decimal or rational result obtained from explicitly selected source numbers and equations.
5. **Floating-point implementation result:** A separate C23 compiler/ABI/libm-dependent approximation; *not* itself a historical-source value or proof of universal error limits.

### Primary research records (all committed; do not rewrite their history)

- `docs/design/candidates/EB5_2_A1_SOURCE_SEMANTICS_REVIEW_DRAFT_V1.md`
- `docs/design/candidates/EB5_2_A1_N2_86KM_SOURCE_CROSSCHECK_V1/SOURCE_FINDINGS.md`
- `docs/design/candidates/EB5_2_A1_N2_86KM_SOURCE_CROSSCHECK_V1/crosscheck_results.csv`
- `docs/design/candidates/EB5_2_A1_N2_PUBLISHED_ERRATA_ADDENDUM_V1.md`
- `docs/design/candidates/EB5_2_A1_NUMERICAL_ACCEPTANCE_DRAFT_V1.md`
- `docs/design/candidates/EB5_2_A1_3_BOUNDARY_RULE_V1/`
- `docs/design/candidates/EB5_2_A1_3_CORRECTED_EVALUATOR_V3/`

Primary publication: COESA/NOAA/NASA/USAF, *U.S. Standard Atmosphere, 1976*, NOAA-S/T-76-1562 / NASA-TM-X-74335, especially Sections 1.2.4, 1.2.6, 1.3.1, Tables 8, 9, 14, 26. <https://ntrs.nasa.gov/citations/19770009539>.

Published secondary errata: AIAA, *Guide to Reference and Standard Atmosphere Models*, G-003C-2010, Section 13.2.7. <https://spacewx.com/wp-content/uploads/2022/11/AIAA_G-003C_2010.pdf#page=40>.

The earlier investigations used text extraction and numerical reconciliation. They did **not** establish an authenticated pixel-level transcription of the disputed original Table 8 row. This limitation remains open.

## 2. Proposed decisions requiring explicit acceptance

| ID | Decision and intended status | Rationale / consequence |
|---|---|---|
| **D01** | **PROPOSE:** direct A1 input is *geometric altitude* `z` in metres, with mathematical domain `0 <= z <= 86'000`; include the exact upper endpoint for standalone A1 validation. | Source equations distinguish geometric altitude `z` from geopotential altitude `H`. No implicit world-axis mapping or extrapolation. |
| **D02** | **PROPOSE:** exact mathematical layer classification for the *already-represented native input*. An exact internal boundary belongs to the layer beginning there. | Layer choice must not depend on a rounded intermediate `H`. Implementation may use independently verified native thresholds or equivalent exact selection. |
| **D03** | **PROPOSE:** adopt the 13 nominal six-decimal *geometric* Table 8 knots below, with piecewise-linear interpolation in geometric altitude for `80'000 <= z <= 86'000`; use a ratio of `1` below 80 km. | Unambiguous, continuous, non-overshooting and testable BBTC convention. **Do not claim USSA76 uniquely mandates arbitrary-point linear interpolation.** |
| **D04** | **PROPOSE, pending approval:** at direct A1 `z=86'000`, retain the terminal nominal geometric Table 8 value `0.999579`. Treat the narrative `0.9995788` as separate source evidence, **not** a silently substituted final knot. | This preserves the existing V3 oracle's precise nominal model. Any change to this choice must regenerate dependent oracle vectors and accuracy reports; it cannot be an undocumented endpoint-only patch. |
| **D05** | **PROPOSE:** use the AIAA-reported corrected helium initial number density `n_He(86 km) = 7.581730 × 10^14 m^-3` when A2 is implemented; label the value and its provenance. | Explicit later published erratum plus Table 14 / Appendix A consistency. Not a claim that original Table 9 printed pixels have been authenticated. |
| **D06** | **PROPOSE:** the *future combined dispatcher* selects A1 for exact represented `z < 86'000`, and A2 for `z >= 86'000`; direct A1 retains its endpoint for tests. | No double ownership at the public seam; exact 86 km goes to A2. This is a combined-dispatcher contract proposal, **not** a claim A2 is implemented. |
| **D07** | **PROPOSE:** preserve independently sourced A1/A2 endpoint definitions without silent smoothing, averaging, clamping, or enforced bitwise equality. | Source precision differences are physically small but far above rounding ULPs. Define continuity diagnostics and permitted source discrepancy separately from numerical approximation error. |
| **D08** | **PROPOSE:** keep disputed Table 8 geopotential `H=84'500 m` ratio **non-normative** for BBTC interpolation and oracle tests until its printed value is authenticated; retain all conflicting evidence. | Neither a searchable `0.999679` nor an alternate `0.999629` is proven to be the intended mathematical interpolant. The geometric knots provide the proposed interpolation inputs. |
| **D09** | **PROPOSE:** do not accept V3's numerical screening envelopes as guaranteed error bounds. | Tolerance acceptance follows scientific-policy approval, separate ABI portability qualification, independently generated holdouts and stated floating-point environment. |

**Acceptance mechanism:** This document must remain a draft until an explicit review decision identifies which IDs are accepted, rejected or amended. A commit of the draft **does not constitute acceptance**. On acceptance, record date, reviewer, exact revision/commit and consequences for tests; only then promote rules to an appropriate EB5.2 candidate contract. Do not edit the sealed EB5.1 section.

## 3. Table 8 nominal geometric knots (D03 proposal)

These are the 13 source-printed nominal decimals as transcribed in the committed source review. Treat each decimal as *exact data in the proposed BBTC tabulated model*, not as an assertion of physically exact molecular composition.

| Geometric `z` (m) | Nominal `M(z)/M0` |
|---:|---:|
| 80'000 | 1.000000 |
| 80'500 | 0.999996 |
| 81'000 | 0.999989 |
| 81'500 | 0.999971 |
| 82'000 | 0.999941 |
| 82'500 | 0.999909 |
| 83'000 | 0.999870 |
| 83'500 | 0.999829 |
| 84'000 | 0.999786 |
| 84'500 | 0.999741 |
| 85'000 | 0.999694 |
| 85'500 | 0.999641 |
| 86'000 | 0.999579 |

For `z_i <= z <= z_(i+1)`, the **proposed** ideal mathematical function is:

`q(z) = q_i + (q_(i+1) - q_i) * (z - z_i) / (z_(i+1) - z_i)`, where `q_i = M(z_i)/M0`.

The final interval is closed at 86 km for direct A1. At a shared knot either adjacent segment yields the same exact decimal nominal value. Floating-point results need only satisfy later accepted numerical bounds; they are not required to reproduce every decimal knot without rounding.

The chosen piecewise-linear function is continuous but generally not differentiable at the knots. That is an explicit modeling consequence and should appear in the user/developer documentation.

## 4. Proposed direct A1 mathematical and output semantics

- Earth-radius/geopotential transform for the 1976 lower model: `H(z) = R0*z/(R0+z)` with selected `R0 = 6'356'766 m`.
- Select lower geopotential layer using D02; pressure comes from the USSA76 layered hydrostatic expression and nominal source constants. The `threshold_fma` implementation is preferred **only as an experimental approximation** of that mathematical model.
- At 80–86 km use the selected nominal Table 8 molecular-mass ratio `q(z)` and distinguish **molecular-scale temperature** `Tm` from **kinetic temperature** `Tkin = q(z)*Tm`.
- Within the adopted lower-model convention, `rho = p*M0/(R_star*Tm)`, **not** `p*M0/(R_star*Tkin)` at 80–86 km.
- The reported formal speed of sound follows the lower-reference model's molecular-scale temperature expression. It must not be represented as a validated continuum-propagation prediction at 86 km.
- Inputs outside the direct model's domain and nonfinite inputs must use existing BBTC error/status semantics and deterministic failure outputs. This worksheet does not add or freeze a new public API.

**Keep separate:** a scientific model error (historical model vs physical weather), a source-precision discrepancy (rounded printed tables), a selected interpolation convention, and native arithmetic rounding error. Do not combine these into a single “accuracy” number.

## 5. 86 km handoff and defined source mismatch (D04–D07 proposals)

Using the *existing committed exact-decimal cross-check's explicitly selected input numbers* (not a claim of physical measurement):

| Quantity at geometric `z = 86'000 m` | Direct A1 nominal lower endpoint | A2 source-based five-species initial condition |
|---|---:|---:|
| Kinetic temperature (K) | 186.867204082790 | 186.867300000000 |
| Pressure (Pa) | 0.373380461831058 | 0.373384490258143 |
| Mass density (kg/m³) | 6.95782378133248 × 10^-6 | 6.95787983274340 × 10^-6 |

Under those printed-constant choices, A2 pressure is about `10.789067713 ppm` greater and density about `8.055882512 ppm` greater than A1. The source narrative also gives a finer 86 km ratio `0.9995788`, which is not identical to D04's nominal six-decimal endpoint.

**Proposed rule:** do not force these independently defined end states to be bit-identical, nor blend or clamp them without a new, explicitly reviewed modeling contract. A future combined query at exactly 86 km uses A2 source initial conditions; direct A1 remains separately callable at that endpoint for scientific verification. A2's species ODEs, upper boundary conditions and physical accuracy require their own acceptance; they are **not** established by this A1 record.

## 6. Unresolved historical provenance — preserve, don't silently 'fix'

**Table 8, geopotential `H=84'500 m`:** Existing searchable 1976 copies show `M/M0=0.999679`, while a separate reproduction gives `0.999629`. At the corresponding printed geometric `z≈85'638.4 m`, D03's candidate interpolant gives approximately `0.99962384`. None of these facts authenticates the originally printed glyphs. Until image-level verification is recorded, label the original row *unresolved* and do not use it as an oracle knot or automatically revise the chosen geometric-side series.

**Table 9 helium:** AIAA G-003C-2010 Section 13.2.7 reports an explicit correction to `7.581730 × 10^14 m^-3`, supported by USSA76 Table 14 and Appendix A. The AIAA publication is subsequent published technical evidence; an actual photo of the 1976 printed page has not been authenticated by the existing research. Record both statements accurately in source notes.

**USSA76 tabulations 80–86 km:** Later AIAA errata notes that some original published material in this region omits a molecular-mass temperature correction. Do not use affected table numbers as automatic ground truth against the defining equations; document exactly which mathematical definition each oracle uses.

## 7. Required verification gates after decisions

| Gate | What would count as progress / completion |
|---|---|
| **A1-N2D** | Reviewer explicitly accepts or amends D01–D09 and source-number precedence; produces a versioned decision record and reconciles the source-review and numerical acceptance drafts. |
| **A1-N3** | Prove native geometric-threshold selection on each supported representation, including `float`, `double` and all advertised `long double` ABIs; verify neighboring representable values. Unsupported ABIs must fail explicitly, not silently demote precision. |
| **A1-N4** | Build a truly independent, previously unused holdout reference set against the **frozen** ideal mathematical model; check precision-specific ULP and relative errors, monotonicity/continuity, Table 8 knots, source-domain endpoints, exceptional inputs and all selected compiler/fenv profiles. |
| **A1-N5** | Review holdout results and numerical error analysis; approve supported ABIs and toolchains, quantified tolerances and limitations, and the final EB5.2 A1 candidate contract. |
| **A2** | Only after A1 sign-off, separately specify and implement upper-region species initial conditions, governing equations, and combined-model integration. |

**Do not:** reinterpret a committed `PASS` as proof of global error bounds; silently rewrite archived CSVs when source policy changes; deploy an ABI-specific hexadecimal threshold on an unverified type; use source-precision ppm discontinuities as evidence of C23 ULP error; or append draft requirements to the authoritative contract without acceptance.

## 8. Documentation placement once accepted

- **Research:** preserve this draft, the source-errata addendum, exact-decimal cross-check and benchmark reports permanently, with their respective commit IDs and statuses.
- **Normative EB5.2 candidate:** transfer only explicitly accepted mathematical rules, domain and interface semantics, and error-budget obligations with traceable decision IDs.
- **C23 Doxygen:** document SI units; geometric vs geopotential; source-number precedence; molecular-scale vs kinetic temperature; reason for native FMA; no implicit `long double` demotion; failure outputs; source-precision limitations.
- **Public model guide:** identify USSA76 as a historical reference atmosphere, not live local weather; list range, interpolation choices, source corrections, 86 km ownership, and limits of the formal acoustic output.

## 9. Review disposition

All nine IDs currently have status **PROPOSED / NOT ACCEPTED**.

- Reviewer / approver: **PENDING**
- Approval date: **PENDING**
- Approved/rejected/amended decision IDs: **PENDING**
- Revised source-number/oracle fingerprint if policy changes: **PENDING**
- Acceptance commit / normative candidate reference: **PENDING**

**Suggested review outcome:** adopt D01–D03 and D05–D09 subject to user approval; give D04 (six-decimal direct-A1 endpoint precedence) explicit, heightened review because changing it changes the ideal model and potentially the final-segment oracle. This draft alone authorizes none of those actions.
