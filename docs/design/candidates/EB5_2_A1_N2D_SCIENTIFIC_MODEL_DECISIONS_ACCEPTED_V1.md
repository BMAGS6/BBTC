# BBTC EB5.2 — A1-N2D Scientific Model Decisions: Accepted Record V1

> **ACCEPTED SCIENTIFIC/MATHEMATICAL MODEL DECISIONS D01–D09.**
> **NOT** acceptance of the V3 C23 evaluator, numerical tolerances, ABI portability,
> A2 implementation, a combined dispatcher, or the authoritative cumulative BBTC
> design contract. This record is a companion to—and does not rewrite—the
> published review draft or historical research evidence.

## 1. Decision authority, status and traceability

- **Approver:** BBTC project owner, by explicit instruction in the project conversation:
  **“Approve D01-D09.”**
- **Approval date:** 2026-12-20 (America/New_York).
- **Disposition:** **D01–D09 accepted as scientific-model and engineering-policy
  decisions**, with exactly the scope and limitations defined below.
- **Approved draft:**
  `docs/design/candidates/EB5_2_A1_N2D_SCIENTIFIC_MODEL_DECISIONS_DRAFT_V1.md`.
- **Approved draft checkpoint:**
  `08d74db7e4572297999d38a85ef7557d33c11908`,
  branch `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
- **Predecessor evidence checkpoint:**
  `091446c9256b9e6ee66e10dcc95b803afe6880cf`.
- **Approval record location:** project conversation of 2026-12-20. This is a
  documentation of the explicit human approval, not a cryptographically signed
  copy of a chat message.
- **Implementation freeze:** no production source or public API is approved or
  altered by this decision record. The EB5.1 seal remains intact.
- **Normative promotion:** the decisions are accepted for A1's scientific model;
  their incorporation into the cumulative EB5.2 contract still requires the
  separate A1-N5 review and contract-consolidation gate.

### Evidence hierarchy

Keep five categories distinguishable in all later documentation: original
historical-source statements, separately published errata, BBTC-chosen
mathematical conventions, mathematical consequences of those choices, and
finite-precision implementation results. In particular, a few-ULP agreement
with BBTC's oracle does not establish physical weather-model accuracy.

## 2. Approved decision register

| ID | Status | Accepted requirement and scope |
|---|---|---|
| **D01** | **ACCEPTED** | Direct dry A1 input is **geometric altitude** `z` in metres, with closed mathematical domain `0 <= z <= 86'000 m`. The direct A1 model includes 86 km for validation; it does not imply any world-axis convention, weather input, or extrapolation. |
| **D02** | **ACCEPTED** | Select each atmospheric layer according to the **exact represented native input** under ideal `H(z) = R0*z/(R0+z)`. Exact internal boundaries belong to the **new/upper** layer. Rounded intermediate geopotential altitude must not be allowed to change the ideal decision. |
| **D03** | **ACCEPTED** | Use the 13 nominal **geometric** Table 8 knots below and **piecewise-linear interpolation in geometric altitude** for `80'000 <= z <= 86'000 m`; use `M(z)/M0 = 1` below 80 km. This interpolant is an explicit **BBTC convention**, not an assertion that USSA76 uniquely prescribes it for arbitrary inputs. |
| **D04** | **ACCEPTED** | For **direct A1 at exactly 86 km**, use the nominal six-decimal geometric Table 8 endpoint `M/M0 = 0.999579`; retain the narrative `0.9995788` as **separate historical precision evidence**, not as a silently substituted knot. |
| **D05** | **ACCEPTED** | For future A2 initial conditions, adopt the **AIAA-reported corrected** helium number density `n_He(86 km) = 7.581730 × 10^14 m^-3`, with erratum provenance. This does not certify A2 or claim original Table 9 page-image authentication. |
| **D06** | **ACCEPTED** | The future **combined** dispatcher owns the seam as `z < 86'000 m` -> **A1** and `z >= 86'000 m` -> **A2**, comparing the represented native input. Direct A1 separately remains valid at exactly 86 km. |
| **D07** | **ACCEPTED** | Preserve independently defined A1/A2 source endpoints. **No hidden smoothing, averaging, clamping, or enforced bitwise equality** at 86 km. Document/model-test physical-source discrepancies independently of floating-point errors. |
| **D08** | **ACCEPTED** | Keep the disputed Table 8 **geopotential** row `H = 84'500 m` **non-normative** for the BBTC interpolant and numerical oracle until original printed-page authentication; do not silently repair or discard the historical transcription variants. |
| **D09** | **ACCEPTED** | Existing V3 ULP screening targets remain **provisional**, not guaranteed correctness bounds or accepted production tolerances. Numerical acceptance requires independent holdouts, specified precision and floating-point environments, and analytical review. |

## 3. Frozen ideal A1 molecular-mass convention (D03–D04)

The following ratios are exact **nominal decimal data for the selected BBTC
mathematical model**. They are not claims that real atmospheric composition is
known exactly to six decimals:

| Geometric `z` (m) | Nominal `q(z) = M(z)/M0` |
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

For `z_i <= z <= z_(i+1)` with the tabulated nominal knot pairs:

`q(z) = q_i + (q_(i+1)-q_i)*(z-z_i)/(z_(i+1)-z_i)`.

This is continuous at all knots; its derivative is not generally continuous.
Use `q(z) = 1` for the directly supported lower domain below 80 km. At shared
knots either ideal interpolation segment gives the same nominal value.

The USSA76 lower-atmosphere transform is
`H(z) = R0*z/(R0+z)`, with `R0 = 6'356'766 m`, and internal geopotential layer
boundaries at `H = 11'000`, `20'000`, `32'000`, `47'000`, `51'000`, and
`71'000 m`. For the direct A1 model, the molecular-scale lower temperature
`T_m` governs the selected hydrostatic pressure/density laws; the **kinetic**
temperature output for the 80–86 km region is `T = q(z)*T_m`. The accepted
model has `rho = p*M0/(R_star*T_m)` and its designated **formal** sound-speed
law; that sound speed is not a claim of continuum-flow validity at 86 km.

The mathematical model's decimal constants and layer-base derivations must
retain source precision and provenance. Native C23 calculations are allowed to
round in a separately qualified manner; they are not promised exact decimal
knot outputs or correctly rounded transcendental functions.

## 4. Explicit 86 km handoff expectations (D04–D07)

At direct-A1 `z = 86'000 m`, the chosen six-decimal `q = 0.999579` applies.
At combined `z = 86'000 m`, the **future A2 model** owns the result, including
its separately specified upper-region temperature and corrected helium
initialization. An A2 query cannot be treated as supported until A2 exists.

Previously committed **exact-decimal source reconstruction** (using printed
source constants and the AIAA-corrected helium initial condition):

| Quantity | Direct A1 nominal endpoint | A2 five-species source initial state |
|---|---:|---:|
| Kinetic temperature (K) | 186.867204082790 | 186.867300000000 |
| Pressure (Pa) | 0.373380461831058 | 0.373384490258143 |
| Mass density (kg/m^3) | 6.95782378133248 × 10^-6 | 6.95787983274340 × 10^-6 |

Under that precise collection of printed constants, the A2 values are about
`10.789067713 ppm` higher in pressure and `8.055882512 ppm` higher in density.
These are **source-model differences**, not implementation error budgets, and
the table is not a prediction of actual atmosphere on any particular day.
No unconditional pressure/density/sound-speed continuity proof is asserted for
an unimplemented A2 region.

## 5. Historical uncertainties and published correction

- **Original Table 8, geopotential `H=84'500 m`:** searchable reproductions give
  `0.999679`, and another rendering gives `0.999629`. Neither is declared an
  authenticated original printed glyph or an authoritative BBTC oracle knot.
  The BBTC geometric interpolation rule is independently defined by D03.
  Obtaining a page image remains desirable historical documentation work.
- **Table 9 helium:** the later AIAA *Guide to Reference and Standard Atmosphere
  Models*, G-003C-2010, Section 13.2.7 reports the correction
  `7.581730 × 10^14 m^-3`; USSA76 Table 14 and Appendix A support it.
  This does not erase the originally extracted `10^10` variant from the audit.
- **Upper temperature and Table 8 printed precision:** retain the distinct
  upper 186.8673 K definition, narrative `q=0.9995788`, and D04's six-decimal
  `q=0.999579` nominal direct-lower endpoint in source notes.
- **Other original table inconsistencies:** some published 80–86 km numerical
  rows do not apply the Table 8 correction consistently; any oracle must state
  whether it follows the selected ideal equations or a specific printed table.

## 6. Milestone gate outcomes and mandatory follow-up work

| Gate | Status following approval | Remaining work |
|---|---|---|
| **A1-N2D (model semantics)** | **APPROVED** | Preserve this acceptance record; later reflect accepted rules in the EB5.2 contract candidate with traceable decision IDs. Original disputed source-row authentication stays open as historical evidence. |
| **A1-N3 (portability)** | **OPEN** | Classify `float`, `double`, and `long double` formats; construct/prove all six native thresholds for each supported type; validate boundary-neighbor classification with an exact mathematical oracle. Never silently demote extended precision. |
| **A1-N4 (holdout)** | **OPEN** | Freeze an oracle implementing D01–D09. Generate new, independently held-out native inputs; check all four output quantities, exception/status behavior, boundary continuity and proposed per-family ULP/relative screening values under documented toolchains and fenv. |
| **A1-N5 (final candidate acceptance)** | **OPEN** | Review holdout and numerical-analysis evidence, decide support matrix/accuracy limits, then promote supported rules into the cumulative EB5.2 design contract candidate. Do not amend the sealed EB5.1 acceptance. |
| **A2 (upper model)** | **NOT STARTED** | Specify five-species initialization and upper-region models, then integrate at the approved exact 86 km handoff; no A2 behavior is implemented or certified here. |

### Acceptance boundaries

The project owner's approval authorizes **D01–D09 scientific-model semantics**.
It does **not** accept the 9,300-vector benchmark maxima as universal bounds,
select a new portable `long double` implementation, sign off a production
library API, seal EB5.2, or approve any future A2 numerical algorithm.
The preferred V3 `threshold_fma` is still a **candidate**, not a shipped model.

## 7. Durable documentation mapping

- **Research evidence:** retain the original draft and all prior CSVs,
  source-errata notes, and code snapshots at their published commits.
- **EB5.2 candidate contract:** reference D01–D09 verbatim or by unambiguous
  identifier and add ABI, tolerance and validation details only after the
  applicable later gates are approved.
- **C23 Doxygen:** describe geometric vs geopotential metres; kinetic vs
  molecular-scale temperature; native FMA and why it addresses cancellation;
  exact-input layer classification; model range, failure outputs, and
  supported floating-point representations.
- **Public model documentation:** explain that USSA76 is a dry *reference*
  atmosphere, not real-time weather; document the model's 80–86 km
  interpolation convention, helium correction, 86 km seam and known source
  precision limits.

## 8. Source register and preservation

1. COESA/NOAA/NASA/USAF, *U.S. Standard Atmosphere, 1976*, NOAA-S/T-76-1562,
   NASA-TM-X-74335. <https://ntrs.nasa.gov/citations/19770009539>.
2. AIAA, *Guide to Reference and Standard Atmosphere Models*, G-003C-2010,
   Section 13.2.7. <https://spacewx.com/wp-content/uploads/2022/11/AIAA_G-003C_2010.pdf#page=40>.
3. Published BBTC cross-check:
   `docs/design/candidates/EB5_2_A1_N2_86KM_SOURCE_CROSSCHECK_V1/`.
4. Published errata evidence:
   `docs/design/candidates/EB5_2_A1_N2_PUBLISHED_ERRATA_ADDENDUM_V1.md`.
5. Published numerical screening targets:
   `docs/design/candidates/EB5_2_A1_NUMERICAL_ACCEPTANCE_DRAFT_V1.md`.
6. Reviewed/approved draft:
   `docs/design/candidates/EB5_2_A1_N2D_SCIENTIFIC_MODEL_DECISIONS_DRAFT_V1.md`.

**Record maintenance rule:** If a future scientific finding requires amending
D01–D09, create a versioned superseding decision with explicit rationale,
affected tests/oracles and a fresh approval; never silently edit the
historical approval or its source evidence.
