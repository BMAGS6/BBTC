# BBTC EB5.2 — A1 Lower-Atmosphere Scientific Audit, Preliminary V1

> **Status: REVIEW EVIDENCE ONLY — NOT ACCEPTED, NOT AN IMPLEMENTATION.**
>
> Date: 2026-12-16. Parent: EB5.1 implementation `35067532c3382dd7899c843a9a6d35c9a0a24509`.
> Intended working branch: `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
>
> This document records **source-checked** atmospheric definitions, **independent arithmetic** performed from a published secondary formulation, and remaining acceptance blockers. It does **not** certify the full U.S. Standard Atmosphere 1976 original tables or approve V3 of the master contract.

## 1. Primary/secondary evidence classification

- **Primary model publication, NASA bibliographic record:** NOAA/NASA/USAF, *U.S. Standard Atmosphere, 1976*, NASA-TM-X-74335 / NOAA-S/T-76-1562. https://ntrs.nasa.gov/citations/19770009539 . The original publication's tables and 80–86 km molar-mass corrections still require line-by-line primary-source cross-check before the acceptance gate can close.
- **Current authoritative independent corroboration:** ITU-R P.835-7 (August 2024), *Reference standard atmospheres*, Annex 1, pp. 2–3, specifically equations (1a), (1b), (2a)–(2g), (3a)–(3g), (4a)–(4b), and (5). https://www.itu.int/dms_pubrec/itu-r/rec/p/R-REC-P.835-7-202408-I!!PDF-E.pdf . ITU specifies that its reference temperature/pressure profiles derive from USSA76; this is **not** independent evidence for USSA76 upper species or acoustic applicability.
- **Secondary numerical reproduction for comparisons only:** PDAS, *Tables of the U.S. Standard Atmosphere, 1976*, especially SI Table 1. https://www.pdas.com/bigtables.html . Values are rounded and are **not** an independent primary oracle, nor evidence of what the original printed standard says about every column.
- **Secondary explanation of the delicate molecular-mass boundary:** FusionSpace HPR atmosphere reference, citing original USSA76 equations (18), (22), (23), (33), (42), and (50), and Table 8. https://hpr.fusionspace.co/physics/atmosphere.html . Its notes explicitly describe the small 80–86 km distinction and a potential difference between equations and rounded printed tables; this must be checked in the original source.

## 2. Confirmed geometric/geopotential convention

In both USSA76-based lower-atmosphere work and ITU-R P.835-7 Annex 1, the effective reference Earth radius is **6,356.766 km** (6,356,766 m). If `Z` is geometric altitude (km) and `H` is geopotential altitude (km), ITU equation (1a) states:

```text
    H = 6356.766 * Z / (6356.766 + Z)
```

The inverse appears in equation (1b). ITU says 86 km geometric corresponds to approximately 84.852 km geopotential. The standard lower-layer bases are **geopotential**, whereas BBTC's proposed caller-facing query uses **geometric altitude**. Never feed geometric altitude directly into a geopotential-layer equation.

### Lower layer table — ITU equations (2a)–(2g)

| Base geopotential H (km) | Molecular-scale temperature gradient (K/km) | Region upper bound H (km) |
|---:|---:|---:|
| 0 | -6.5 | 11 |
| 11 | 0 | 20 |
| 20 | +1.0 | 32 |
| 32 | +2.8 | 47 |
| 47 | 0 | 51 |
| 51 | -2.8 | 71 |
| 71 | -2.0 | ~84.852 |

The reference sea-level values in the ITU formulation are temperature **288.15 K** and static pressure **1,013.25 hPa** (101,325 Pa). ITU specifies pressure in hPa, so BBTC must explicitly convert to SI pascals; do not forget the factor of 100.

## 3. Lower pressure equation and source consistency

ITU Annex 1 equations (3a)–(3g) give pressure for each layer, including the hydrostatic exponential when the temperature gradient is zero. Their printed coefficient `34.1632` is *rounded*. For BBTC's exact USSA76 model, adopt the 1976 source's actual constants and recursively derive boundary pressures rather than copying rounded ITU coefficients as the canonical implementation.

Mathematical structure for a layer with base geopotential altitude `H_b`, base molecular-scale temperature `T_b`, base static pressure `P_b`, gradient `L` (K/km), and hydrostatic constant `K` in K/km:

```text
  T_m(H) = T_b + L*(H - H_b)
  P(H)   = P_b * (T_b / T_m(H))^(K/L)    for L != 0
  P(H)   = P_b * exp(-K*(H-H_b)/T_b)     for L == 0
```

The constants, units, exponent signs and base-pressure recursion must be verified against USSA76 before being frozen. This symbolic expression is the review target, not a new authoritative source.

## 4. **Mandatory V3 correction:** molecular-scale vs thermodynamic/kinetic temperature

EB5.1's sealed `bbtc_eb_atmosphere_sample_*_t.temperature_k` explicitly denotes **thermodynamic temperature**. However, USSA76's lower seven layer equations are expressed in **molecular-scale temperature** `T_m`. In the lower standard, they are related by the mean-molecular-weight ratio `T = T_m * (M/M0)` (see USSA76 equations (22), (42) and Table 8 as cited in secondary technical explanations).

Near 80–86 km, `M/M0` is not necessarily exactly one. At the 86 km transition, ITU Annex 1 eq. (4a) gives a high-region kinetic temperature of **186.8673 K** for 86–91 km; the lower molecular-scale extrapolation gives about **186.946 K**. Treating both as the same temperature creates a small but real physical and API-definition inconsistency. Exact handoff and original table conventions remain **OPEN**, not accepted.

**Proposed resolution for the next contract revision:**

1. Public lower sample `temperature_k` represents *kinetic/thermodynamic temperature*, not raw molecular-scale `T_m`.
2. Internally preserve distinct `T_m`, `M(z)/M0`, and `T`, and derive each output from the scientifically specified quantity. Do not use a single `T` value for everything by accident.
3. Pressure, density, and formal sound-speed calculations must reference the source's own definitions; a physical flow-regime applicability guarantee must **not** be inferred from an available reference `a` value.
4. Freeze the 86 km overlap only once original USSA76 Table 8, its temperature equations and adjacent published table values have been independently reconciled.

## 5. Provisional calculated lower-reference checkpoints

The following are **arithmetic cross-checks**, not independently certified acceptance-oracle values. They were calculated afresh from the seven layer lapse values, the geometric/geopotential conversion, sea-level `T_m = 288.15 K`, `P = 101325 Pa`, and hydrostatic constant `K = 34.1631947 K/km`, recursively propagating layer pressures. Values rounded here are to be compared with the *original standard* and 2024 ITU/PDAS secondary reproductions; they are not copied from BBTC code.

| Geometric Z (m) | Geopotential H (km) | Molecular-scale T_m (K) | Static pressure (Pa) |
|---:|---:|---:|---:|
| 0 | 0.000000 | 288.150 | 101325.000 |
| 1,000 | 0.999843 | 281.651 | 89876.285 |
| 10,000 | 9.984293 | 223.252 | 26499.898 |
| 11,000 | 10.980998 | 216.774 | 22699.961 |
| 20,000 | 19.937272 | 216.650 | 5529.312 |
| 32,000 | 31.839719 | 228.490 | 889.064 |
| 47,000 | 46.655047 | 269.684 | 115.851 |
| 51,000 | 50.594086 | 270.650 | 70.458 |
| 71,000 | 70.215746 | 216.846 | 4.480 |
| 80,000 | 79.005712 | 198.639 | 1.052474 |
| 86,000 | 84.852046 | 186.946 | 0.373380 |

**Critical:** The 80–86 km table's `T_m` column is **not** equivalent to the complete accepted public temperature output until the molecular-weight correction is incorporated. Do **not** turn this table into finalized tests as-is.

## 6. Unresolved acoustic interpretation (V3 blocker still open)

- V3 says the original principal sound-speed tables end at 86 km, and the separate rich upper result should not fabricate a continuum speed. Preserve the latter sound-engineering principle.
- However, the PDAS **secondary reproduction** contains computed `c` entries *above 86 km*. That does not prove the original USSA76 principal printed tables contain the same entries, or that sound propagates conventionally at those altitudes. **The V3 wording about the original tables must be checked against the primary document, not assumed proven.**
- The final contract should distinguish a model-defined *formal/equilibrium acoustic coefficient* from a guarantee that fluid-acoustic and aerodynamic continuum assumptions hold for a specific characteristic scale. Applicability cannot be decided from geometric altitude alone.

## 7. A1 outstanding work — do not declare gate closed

- [ ] Inspect original USSA76 Part 1 equation and table pages (especially lower molecular-weight/temperature and acoustic formulas) and Part 4 values.
- [ ] Record exact source page numbers and verified constants (`g0`, gas constant, molar mass, molecular-weight correction table) and note any typography/rounding issues.
- [ ] Independently reconcile **kinetic** `T`, `T_m`, pressure, density, and speed of sound at 80, 85, 86 km, including sided limits.
- [ ] Derive and lock full source values for all layer boundaries and `nextafter` adjacent values for float/double/long double.
- [ ] Decide the declared meaning of a returned acoustic speed near 86 km and the downstream length-dependent flow-regime policy.
- [ ] After the above, incorporate reviewed results into an acceptance-ready EB5.2 contract revision. Nothing from this memo is automatically normative.

## 8. Version-control disposition

The three V1/V2/V3 candidates remain **untracked, unaccepted drafts** under `docs/design/candidates/`. This memo should be treated the same way. Do not alter existing sealed EB5.1 commits/tags. Do not append an unverified A1 calculation table to the authoritative cumulative `docs/design/BBTC_EXTERNAL_BALLISTICS_DESIGN_CONTRACT.md`.
