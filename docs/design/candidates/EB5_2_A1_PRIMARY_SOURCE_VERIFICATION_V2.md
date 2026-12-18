# BBTC EB5.2 — A1 Primary-Source Lower-Atmosphere Verification V2

> **Status: SCIENTIFIC REVIEW EVIDENCE — NOT AN ACCEPTED CONTRACT, NOT PRODUCTION CODE.**
>
> Prepared 2026-12-16. Parent implementation: `35067532c3382dd7899c843a9a6d35c9a0a24509`.
> Working branch: `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
> Supersedes only the *analysis* in `EB5_2_A1_LOWER_ATMOSPHERE_SCIENCE_AUDIT_V1.md` where explicitly noted; prior drafts remain unchanged.
>
> **Scope:** USSA76 lower, dry reference atmosphere for geometric altitude `0 ≤ Z ≤ 86,000 m`; molecular-scale/kinetic-temperature distinction, lower pressure/density/formal acoustics, and the 86 km handoff. No humidity or upper-species integration is implemented or approved by this memo.

## 1. What is now independently source-confirmed

Primary scientific authority: NOAA/NASA/USAF, *U.S. Standard Atmosphere, 1976* (NASA-TM-X-74335, NOAA-S/T-76-1562), particularly its **printed** Tables 2, 4, 8 and Equations (18), (19), (22), (33a), (33b), (42), and (50):

- NASA NTRS metadata: https://ntrs.nasa.gov/citations/19770009539
- Original complete publication (NASA-hosted): https://ntrs.nasa.gov/api/citations/19770009539/downloads/19770009539.pdf
- ITU independent publication for lower reference profile **corroboration**, *ITU-R P.835-7*, 2024, Annex 1, Equations (1)–(3): https://www.itu.int/dms_pubrec/itu-r/rec/p/R-REC-P.835-7-202408-I%21%21PDF-E.pdf
- PDAS secondary reproduction, for rounded table checks only: https://www.pdas.com/bigtables.html

The 1976 standard is the **authority defining USSA76**; 2024 ITU confirms corresponding reference lower-layer temperature and pressure behavior, but is not an independent oracle for every thermodynamic or acoustic property. PDAS's numerical tables are secondary and may retain a historical 80–86 km presentation discrepancy.

### A1.1 Constants (source Table 2 and its explanatory text)

| Meaning | Symbol | Canonical USSA76 value | Units |
|---|---|---:|---|
| Effective Earth radius for lower geopotential conversion | `r0` | 6,356,766 | m |
| Sea-level standard gravity | `g0` | 9.80665 | m/s² |
| Universal gas constant as adopted by **this reference** | `R*` | 8,314.32 | J/(kmol·K) |
| Sea-level mean molecular weight | `M0` | 28.9644 | kg/kmol |
| Sea-level molecular-scale/kinetic temperature | `T0` | 288.15 | K |
| Sea-level static pressure | `P0` | 101,325 | Pa |
| Adopted lower-region heat-capacity ratio for formal acoustics | `gamma` | 1.40 | dimensionless |

**Transcription caveat:** The searchable NASA PDF rendering of Table 2 presents an erroneous exponent for `R*`, while the narrative immediately following it explicitly states `8.31432 × 10^3 N·m/(kmol·K)`. The physically consistent and source-explained value is **8,314.32**. Before normative freeze, inspect the printed page image for the original exponent; never copy the web transcription's `10^-3` blindly. These are *historical reference constants*, not claims of currently best fundamental constants.

### A1.2 Geometric/geopotential distinction (source Equations 18–19)

For geometric altitude `Z` and geopotential altitude `H`, both in metres:

```text
H = r0 * Z / (r0 + Z)
Z = r0 * H / (r0 - H)
```

Geopotential *layer bases* must not be mistaken for geometric altitude thresholds. A geometric altitude of 86 km maps to `H ≈ 84,852.045845 m`, while the source's last tabulated base is `H7 = 84,852.0 m` (rounded). The contract must specify whether the actual geometric endpoint or rounded tabular base is used in boundary computation, and account for the tiny difference in testing.

### A1.3 Seven defined lower layers (source Table 4)

| Base geopotential H (km) | Corresponding geometric Z (m), derived | Base molecular-scale Tm (K), derived | Base pressure P (Pa), derived | dTm/dH (K/km) |
|---:|---:|---:|---:|---:|
| 0 | 0.000000 | 288.150000 | 101325 | -6.5 |
| 11 | 11019.067832 | 216.650000 | 22632.0640 | +0.0 |
| 20 | 20063.123682 | 216.650000 | 5474.88867 | +1.0 |
| 32 | 32161.903223 | 228.650000 | 868.018685 | +2.8 |
| 47 | 47350.092222 | 270.650000 | 110.906306 | +0.0 |
| 51 | 51412.479626 | 270.650000 | 66.9388731 | -2.8 |
| 71 | 71801.970675 | 214.650000 | 3.95642043 | -2.0 |

Pressure and temperature in this table, apart from the prescribed first values, were independently **calculated** from Table 4 / Equations (33a,b), not copied from production BBTC or taken as independently printed table results. The geometric layer boundaries are a conversion; the source's specified `H` bases remain normative.

## 2. Governing lower-atmosphere calculations

For a layer base `(Hb, Tmb, Pb)` and temperature gradient `Lb = dTm/dH`, with **consistent SI units**:

```text
Tm(H) = Tmb + Lb*(H-Hb)

L_b != 0: P(H) = Pb * (Tmb/Tm(H))^(g0*M0/(R*Lb))
L_b == 0: P(H) = Pb * exp(-g0*M0*(H-Hb)/(R* Tmb))

rho(H) = P(H) * M0 / (R*Tm(H))
T_kinetic(Z) = Tm(H(Z)) * (M(Z)/M0)
a_formal(H) = sqrt(gamma * R*Tm(H)/M0)
```

**Units:** `R*` in J/(kmol K), `M0` in kg/kmol, `H` in m, `Lb` in K/m, `P` in Pa, `rho` in kg/m³, `a` in m/s. The equivalent reference's K/km form requires a corresponding altitude unit conversion. The sign of the power in Equation (33a) comes from placing `Tmb/Tm` inside the parentheses; do not reverse both sign and ratio unintentionally.

Source traceability: geometric transform Eq. (18); molecular-scale/kinetic Eq. (22); pressure Eq. (33a,b); density Eq. (42); formal sound speed Eq. (50).

**Correctness rule for the sealed EB5.1 sample:**

- `temperature_k` must receive **kinetic thermodynamic temperature** `T_kinetic`, not `Tm`, in the 80–86 km correction region.
- `absolute_pressure_pa` receives `P`.
- `air_density_kg_per_m3` receives **`P*M0/(R*Tm)`** (equivalently `P*M/(R*T_kinetic)`), not naive `P*M0/(R*T_kinetic)` after `M` begins changing.
- `speed_of_sound_m_per_s`, if the reviewed model exposes it, is the **standard's formal** Eq. (50) value using `Tm`; it is *not* an unqualified physical claim of propagating continuum sound at high altitudes.

These fields remain the four values of the sealed EB5.1 API. No new EB5.1 fields or validation rules are proposed here.

## 3. Source Table 8 and the corrected 80–86 km temperature

The reference prescribes an altitude-dependent `M/M0` over 80–86 km and explains that its original numerical tables did **not** consistently incorporate this after-the-fact correction. Thus a strict numeric match to every old printed row is **not** evidence that a more accurate equation-based implementation is wrong.

For exact **geometric Table 8 tabulation knots** relevant to this audit:

| Geometric Z (m) | Source Table 8 M/M0 (rounded) |
|---:|---:|
| 80,000 | 1.000000 |
| 80,500 | 0.999996 |
| 81,000 | 0.999989 |
| 82,000 | 0.999941 |
| 83,000 | 0.999870 |
| 84,000 | 0.999786 |
| 85,000 | 0.999694 |
| 85,500 | 0.999641 |
| 86,000 | 0.999579 |

**Precision caveat:** Table 8 gives these ratios rounded to six fractional digits. The standard elsewhere describes the 86-km value as approximately `M=28.9522 kg/kmol`, while the upper model explicitly defines `T(86 km) = 186.8673 K`. Calculating `Tm(86 km) * 0.999579` therefore approaches the upper boundary temperature but is not expected to reproduce all its last decimal digits exactly. Do **not** tighten a test beyond the source's available precision or demand a false bit-exact boundary equality.

**A source-transcription problem was detected:** An extracted left-hand Table 8 row at geopotential `H = 84,500 m` reports `0.999679`, which appears inconsistent with neighboring values and the corresponding geometric-side progression. Verify the scanned original before using that datum; this memo's numerical vectors use only the geometric-side entries listed above.

**Interpolation is not settled:** Table 8 is tabulated at 500-m intervals; the production behavior between knots must be defined and justified. No interpolation scheme is accepted yet. The proposed vectors avoid interior points requiring an unapproved interpolant.

## 4. Independent high-precision arithmetic checkpoints (PROVISIONAL)

Calculation method: decimal arithmetic at **48 significant digits**, using the adopted historical constants above, recursive base pressures from the 7 geopotential layers, and geometric/kinetic correction at only *tabulated geometric knots*. This computation was performed separately from BBTC's C implementation and from CoH, but is still a **derived cross-check** and **not yet a separately published independent table oracle**.

| Geometric Z (m) | H (km) | Molecular Tm (K) | Table 8 M/M0 | Kinetic T (K) | P (Pa) | rho (kg/m³) | Formal a (m/s) |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 0.000000 | 288.150000 | 1 | 288.150000 | 101325.000000 | 1.224999156 | 340.294108 |
| 1,000 | 0.999843 | 281.651022 | 1 | 281.651022 | 89876.285187 | 1.111658985 | 336.434701 |
| 10,000 | 9.984293 | 223.252093 | 1 | 223.252093 | 26499.898139 | 0.4135104289 | 299.531766 |
| 20,000 | 19.937272 | 216.650000 | 1 | 216.650000 | 5529.311892 | 0.08890991509 | 295.069597 |
| 51,000 | 50.594086 | 270.650000 | 1 | 270.650000 | 70.458009 | 0.0009069015339 | 329.798847 |
| 80,000 | 79.005712 | 198.638576 | 1 | 198.638576 | 1.052474 | 0.00001845803204 | 282.538031 |
| 85,000 | 83.878413 | 188.893174 | 0.999694 | 188.835372 | 0.445681 | 0.000008219500504 | 275.520076 |
| 86,000 | 84.852046 | 186.945908 | 0.999579 | 186.867204 | 0.373380 | 0.000006957823781 | 274.096254 |

**Expected cross-check behavior:** Values at 0, 10, 20, 51, 80 and 85 km agree at the displayed rounded precision with independent PDAS table columns for pressure, density, and formal acoustic speed. PDAS shows `T ≈ 188.893 K` at 85 km, corresponding to the **uncorrected molecular-scale value**; corrected kinetic temperature from Table 8 is approximately **188.835 K**, not that PDAS temperature column. Likewise, at 86 km this calculation produces **186.8672 K** from rounded Table 8, compared with the upper-segment defined kinetic temperature **186.8673 K**. Treat this small discrepancy as source-precision evidence, not an implementation failure.

The computation must also be regenerated for `float`, `double`, and `long double` using **native-family** implementations, with tolerances and source rounding budgets stated per family. These decimal values are mathematical review points, not automatic binary-floating expected bit patterns.

## 5. Acoustic applicability (source Section 1.3.10, Equation 50)

The original standard explicitly limits the formal speed-of-sound equation to small ambient perturbations and explains that increasing attenuation progressively restricts the practical concept of sound speed at altitude. Its **main sound-speed tables terminate at 86 km**, even though a mathematical expression can be evaluated elsewhere. Therefore:

- It is reasonable to expose **source-defined formal acoustic coefficient** as part of the lower USSA76 result up to the stated endpoint, with its caveat documented.
- It is **not reasonable** to infer that ordinary continuum gas acoustics and all continuum aerodynamic drag laws are physically applicable merely because a nonzero numerical `a` exists.
- Upper-region species results should not silently synthesize an EB5.1 continuum sample outside a separately reviewed applicability contract.
- Flow regime is geometry-dependent and requires a characteristic length scale (and appropriate molecular collision assumptions); **altitude alone is insufficient** to classify it for every object.

This closes the *documentary uncertainty* in V1 about what the original actually says regarding acoustic tables. It does **not** certify ballistic flow regime physics.

## 6. A1 review disposition — partial closure, NOT an accepted EB5.2 contract

| A1 item | Status |
|---|---|
| Source constants `r0`, `g0`, `R*`, `M0`, `T0`, `P0`, `gamma` | Confirmed from source and text, with PDF-transcription caveat for `R*` |
| Seven lower layer bases/lapse gradients | Confirmed from primary Table 4; ITU corroboration |
| Hydrostatic lower pressure equations and geometric conversion | Confirmed from primary equations (18), (33a,b) |
| Density and formal acoustic formula semantics | Confirmed from primary equations (42), (50) |
| Table 8 correction and published-table discrepancy | Confirmed from primary text and table (rounded ratios) |
| 80/85/86 km derivative-based arithmetic checks | Derived and cross-checked; source precision limits documented |
| Specific interpolation between Table 8 knots | **OPEN**; source/image verification and decision required |
| Exact 86 km lower/upper tie-break and rounding policy | **OPEN**; must document inclusive/exclusive evaluator boundaries |
| Original printed Table 8 doubtful transcription row | **OPEN**; verify original page image |
| Float/double/long-double error budgets and adjacent-boundary checks | **OPEN**; freeze with API/test review |
| Independent primary published Part 4 table extraction | **OPEN**; numeric baseline still needs primary printed-table comparison |

**Required EB5.2 Candidate V4 corrections before acceptance:** (1) replace a generic dry-law density expression `rho=p/(R_d*T)` where `T` ambiguously means the *corrected kinetic temperature* with the mathematically correct `rho=p*M0/(R*Tm)`; (2) explicitly document the formal Eq. (50) sound speed's use of `Tm`; (3) preserve the kinetic `temperature_k` field and rounded `M/M0` correction; (4) ensure source tables and interpolation limitations are separately declared; (5) keep 0–86 km lower and 86–1,000 km upper implementation gates distinct. Do not append V3 or this report to the authoritative master contract as a finalized requirement.

## 7. Repository and licensing discipline

- BBTC is distributed under its custom **BBTC Source-Available License v1.0**, not BSD; no part of this memo changes licensing.
- The scientific definitions are attributed to their sources. Reimplement mathematical relationships independently; avoid copying external implementations or model datasets without verifying licensing and redistribution terms.
- This document is a **review artifact only** and should remain uncommitted alongside V1–V3/A1-V1 until the accepted design is ready. Sealed EB5.1 tag and commit are immutable.
