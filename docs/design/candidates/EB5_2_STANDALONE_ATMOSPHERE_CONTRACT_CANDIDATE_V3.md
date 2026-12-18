# BBTC EB5.2 — Offline-First Composable Atmosphere: Design Contract Candidate V3

> **Status: UNACCEPTED DESIGN CANDIDATE — REVIEW REQUIRED.**
>
> Prepared: 2026-12-16. Supersedes V2 **for review purposes only**; retains V1
> and V2 as historical drafts, not as competing authoritative contracts.
>
> Parent implementation: `35067532c3382dd7899c843a9a6d35c9a0a24509`,
> annotated tag `eb5.1-implemented-20261214`.
>
> Intended branch: `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
>
> **Licensing correction:** BBTC is proprietary source-available software under
> **BBTC Source-Available License, Version 1.0** (`LICENSE.md`, effective
> 2026-10-04). It is **not** BSD-licensed or otherwise assumed open-source.
>
> This candidate is neither an accepted change to the cumulative contract nor
> a production implementation. In this document `MUST` means **proposed**
> normative language, operative only following a separately verified contract
> acceptance. Proposed names and types are **not** yet public API commitments.

## 0. Review disposition / what is and is not frozen

This revision incorporates a focused review of the primary NOAA/NASA/USAF
*U.S. Standard Atmosphere, 1976*. It is still **unaccepted**, and is NOT a
claim of complete independent numerical verification.

### 0.1 Corrections and stronger preliminary decisions

1. The reference's exospheric-temperature parameter is **1000.0 K**, not the
   1500 K constant previously used by the original BBTC / CoH approximations.
   Source: USSA76 Part 1, Table 2C and equation (31). This is a *reference
   asymptote*, not a universal upper-atmosphere temperature.
2. The standard models N2, O, O2, Ar and He above 86 km but **defines atomic
   hydrogen only from 150 to 1000 km**. Before 150 km, an unavailable hydrogen
   value must not masquerade as a measured or physically exact zero. See Part 1,
   equation (39) and the description following that equation.
3. USSA76 Part 1, equation (50), provides an acoustic speed through the lower
   atmosphere, but the published principal sound-speed tables **end at 86 km**.
   Do not apply that continuum-acoustic result indiscriminately to R-U.
4. The model's upper temperature segments are 86-91, 91-110, 110-120 and
   120-1000 km geometric. The upper mixture is *not* a continuation of a
   simple hydrostatic dry-air law. Source: USSA76 Part 1, Tables 5-7, and
   Part 2, section 2.2.4.
5. Preserve the exact project licensing authority:
   `LICENSE.md`, **BBTC Source-Available License 1.0**, effective 2026-10-04.
   A scientific formula's public availability does not automatically authorize
   copying a third-party implementation or redistributing its coefficients.

### 0.2 Still unresolved before acceptance

- Independently reconcile published lower and upper tables (not just the model
  formulas) and exact reference page/table identifiers.
- Decide the exact meaning of the lower `temperature_k` field near 86 km:
  molecular-scale and kinetic temperatures are not universally identical.
- Decide whether the lower evaluator's closed upper endpoint should be 86 km,
  and how its acoustic result is characterized at that boundary.
- Review precise upper result data layout and availability flags for C23/C++
  interoperability across native precision families.
- Select and independently validate the upper numerical integration strategy,
  native precision tolerances and representation/underflow policy.
- Complete output-zeroing, diagnostics and adapter configuration truth tables.

## 1. Change ledger from Candidate V1

1. Treat offline-first/no implicit networking as an enforceable system boundary.
2. Require model composition by explicitly compatible *physical capabilities*,
   not arbitrary mixing of outputs from unrelated complete atmospheres.
3. Extend the required EB5.2 **reference-model program** to the U.S. Standard
   Atmosphere 1976 **0–1,000 km**, with independently certified implementation
   gates for 0–86 km and 86–1,000 km.
4. Define an additional upper-atmosphere result concept for constituent number
   densities and kinetic temperature. Do not weaken or enlarge the sealed
   EB5.1 four-field sample.
5. Keep humidity-aware measured local air and live/data-driven variability as
   separate models; the former remains mandatory before CoH physical-air-state
   cutover. Do not presume the 1976 standard represents actual daily weather.
6. Explicitly consider rarefied-gas applicability, characteristic length,
   molecular mean free path, and acoustic meaning; do not pretend that
   continuum aerodynamic methods are universal above 86 km.
7. Record the actual BBTC source-available license and require a provenance,
   redistribution, and license review for third-party software/data.
8. Preserve all prior accepted B4/B5/EB5.1 behavior and the two immutable
   EB5.1 milestone tags.

## 2. Purpose and scientific scope

EB5.2 is the first built-in **BBTC-owned**, scientifically sourced physical
atmosphere implementation. It SHALL operate independently of any game engine,
renderer, network service, weather service, user interface, file-format parser,
or data download. A program using only the library and its bundled reference
constants/tables MUST be able to evaluate the supported standard atmosphere.

The following are distinct capabilities, not interchangeable names:

- **R-L (reference lower):** reproducible U.S. Standard Atmosphere 1976 for
  geometric altitude 0 through 86,000 m, including rigorously qualified
  thermodynamic/acoustic samples where scientifically applicable.
- **R-U (reference upper):** the *actual upper-altitude formulation* of U.S.
  Standard Atmosphere 1976 for geometric altitude 86,000 through 1,000,000 m,
  including temperature and neutral-species number densities. It MUST NOT be
  simulated by simply extending a dry-air exponential pressure law.
- **M (measured local moist air):** thermodynamic closure from coincident local
  absolute pressure, temperature, and specified water-vapor content; this is
  a separately certified capability, required before default CoH cutover.
- **P (calibrated profile):** elevation-dependent state derived from a fully
  specified local reference state and explicit vertical closure assumptions.
- **D (external data):** caller-supplied, immutable observed/reanalysis/forecast
  snapshots and potentially empirical upper-atmosphere model inputs.

The numerical library MUST NOT represent an idealized reference value as an
observation or a forecast. More native floating-point digits do not establish
more physical accuracy.

**Milestone interpretation:** EB5.2 is an implementation *program*, with
`R-L` certified before `R-U`. A lower-only implementation is a valid
intermediate gate, but **is not completion of this V2 EB5.2 scope**. Each gate
requires independently recorded evidence. If the upper implementation grows
beyond reasonable review size, the milestone must be explicitly re-scoped and
reaccepted instead of being quietly omitted.

## 3. Immutable lower-level contracts

The following are inherited and MUST NOT be reopened implicitly:

1. EB5.1 atmosphere sample fields, order and native scalar families:
   `temperature_k`, `absolute_pressure_pa`, `air_density_kg_per_m3`,
   `speed_of_sound_m_per_s`.
2. EB5.1 provider and environment-composition signatures, single-dispatch
   callback counts, borrowed context lifetime, order, and zero-on-failure.
3. B4/B5 status and validation semantics and native `float`, `double`,
   `long double` paths. Do not change the `bbtc_status_e` representation or
   status values under the guise of introducing a new physical model.
4. Separation of wind from thermodynamics. An explicit calm-wind selection
   and a caller-supplied wind provider remain valid; neither is implicit
   planetary rotation or weather prediction.
5. No assumed world-up axis, default map datum, voxel scaling or game state.
6. No hidden mutable global state, allocation in the numerical hot path, or
   implicit environmental correction of supplied measurements.

A concrete scientific model may impose *stricter* internal physical closure
than the permissive generic EB5.1 sample validator; it MUST NOT change that
validator's public contract.

## 4. Offline-first is an API and dependency invariant

### 4.1 Forbidden implicit behavior

The core BBTC atmosphere library SHALL NOT:

- open network sockets, perform DNS lookups, access HTTP endpoints, contact
  licensing/authentication servers, send telemetry, or auto-download inputs;
- load a model from a network resource because a dataset is missing or stale;
- silently fetch current solar, geomagnetic, weather, or geographic data;
- silently fall back from a requested input-driven model to a different
  model, epoch, weather station or reference atmosphere;
- require cloud-hosted infrastructure for build, link, startup or evaluation.

Build tools may independently retrieve dependencies only through the project's
*explicitly configured build process*; no runtime network behavior is thereby
implied or authorized.

### 4.2 Permitted adapters

A future optional network-capable host component MAY fetch data only after
**explicit application/user opt-in**. BBTC's numerical API shall accept
caller-owned, immutable, already-provisioned model inputs or snapshots, not
network locators. The adapter owns consent, timeouts, validation, persistence,
cache security, and network failure handling.

A locally loaded observation, table, or space-weather index is not a live
network dependency. Such a data source MUST identify its provenance, units,
time validity, spatial coverage and missing-data policy. A fixed reference
model MUST work even when no external dataset is supplied.

### 4.3 Determinism

Repeated queries against the same immutable configuration and supplied data
MUST use unchanged model assumptions, including for out-of-order callback
requests. Determinism is subject to documented native-math portability
limits; cross-platform bitwise identity of `exp`, `pow`, or numerical
integration is not promised without a separately specified reproducibility
backend.

## 5. Composable physics without incompatible state mixing

A model's **capability descriptor** (conceptual, not yet an accepted struct)
SHOULD identify:

- output type and whether it is a measured, reference, forecast, or estimated
  quantity;
- physical domain, geographic/time constraints, planet/altitude
  reference, and model revision;
- independent variables and any calibrated reference state;
- whether species densities, gas composition, temperature, pressure,
  heat-capacity ratios, density and sound speed come from the *same* closure;
- assumptions concerning hydrostatic equilibrium, diffusion, ideal gas,
  molecular mass, humidity, and local thermodynamic equilibrium;
- numerical precision and external-data provenance;
- license and redistribution provenance for model tables/software.

**Composition is conditional.** It is forbidden to pair temperature from
model A with density from model B and then declare the result physically
self-consistent without a documented reconciliation equation or compatible
joint model. Likewise, a pressure profile inferred from an altitude datum
shall not overwrite an independently measured *local absolute pressure*.

Permissible composition examples (each requires its own contract):

- R-L temperature + R-L hydrostatic pressure + R-L gas constants + R-L
  derived density/acoustic response;
- measured local temperature + measured local absolute pressure + measured
  water vapor + one validated moist-air equation of state;
- R-U temperature and per-species density fields + an explicitly compatible
  ideal-mixture or upper-atmosphere closure, within its own applicability
  limits;
- an atmosphere provider + an independent EB5.1 wind provider.

Potential later empirical enhancements (e.g. NRLMSIS, JB2008, DTM) do not
become automatically compatible with R-U simply because their altitude
intervals overlap. Substituting a whole empirical profile is a legitimate
new model; mixing its individual state fields is a separate scientifically
reviewed capability.

## 6. Reference USSA76: lower and upper physics

### 6.1 Primary source

Normative source candidate:

- NOAA / NASA / USAF, *U.S. Standard Atmosphere, 1976*,
  NOAA-S/T-76-1562 / NASA-TM-X-74335.
  NASA bibliographic record: https://ntrs.nasa.gov/citations/19770009539
  NOAA public edition:
  https://www.ngdc.noaa.gov/stp/space-weather/online-publications/miscellaneous/us-standard-atmosphere-1976/us-standard-atmosphere_st76-1562_noaa.pdf

The publication defines a *standard* from Earth's surface to 1,000 km. Its
0–86 km regime uses a lower-atmosphere hydrostatic/molecular-scale
formulation; its 86–1,000 km regime uses a different kinetic-temperature and
species-diffusion formulation. **86 km is a mathematical/model handoff, not a
fixed physical exobase or an on/off switch for particle collisions.**

### 6.2 Altitude and datum

- `geometric_altitude_m` is geometric height in metres above the reference
  standard's mean-sea-level surface, *not* an arbitrary game Y coordinate.
- `geopotential_altitude_m` is the standard's effective-gravity height for
  lower-layer integration.
- The candidate conversion uses the source's effective Earth radius:
  `H = r_ref * Z / (r_ref + Z)`, both in metres.
- The proposed direct reference evaluators take **geometric altitude**.
- A world-position adapter must explicitly define a known reference altitude,
  coordinate origin, world-unit scale and a unit up vector (or stronger
  specified transform). No automatic geoid/ellipsoid conversion is permitted.
- The reference is Earth-only. A game with fictitious gravity/planetary radius
  cannot claim to be evaluating the Earth USSA76 law by merely substituting
  those parameters. A configurable non-Earth atmosphere requires its own
  separately named physical-model contract.

### 6.3 Lower-layer constants and table — review candidate, not frozen

The following lower-layer values are presented to focus source review. **Do
not certify them as an independent acceptance oracle until verified against
specific tables and formula passages in the primary standard**, including
molecular-scale vs kinetic temperature near the upper handoff.

| Quantity | Preliminary value | Units |
|---|---:|---|
| Standard gravity `g0` | 9.80665 | m/s² |
| Effective geopotential radius `r_ref` | 6,356,766 | m |
| Sea-level molecular-scale temperature | 288.15 | K |
| Sea-level absolute pressure | 101,325 | Pa |
| Reference universal gas constant | 8,314.32 | J/(kmol·K) |
| Reference mean dry-air molar mass | 28.9644 | kg/kmol |

Proposed lower-layer base geopotential altitude and `dT_m/dH` values:

| Base H (km) | Molecular-scale lapse (K/km) |
|---:|---:|
| 0 | −6.5 |
| 11 | 0 |
| 20 | +1.0 |
| 32 | +2.8 |
| 47 | 0 |
| 51 | −2.8 |
| 71 | −2.0 |

The top of the lower model is **86 km geometric**, corresponding to
approximately **84.852 km geopotential**. Temperature definitions and
molecular-weight correction near that handoff require *particular care*.
It is not scientifically safe to equate every `T_m` value with the upper
region's kinetic temperature without checking the standard's definition.

For a region in which the governing lower-layer gas relation and constant
molecular-scale gas constant apply, the model's published hydrostatic
integration SHALL be followed. The familiar idealized equations can guide
review, but are **not substitutes for the standard's complete definitions**:

```text
    T_m(H) = T_b + L_b * (H - H_b)
    p(H)   = p_b * (T_b / T_m(H)) ^ (g0 / (R_d * L_b))  [L_b != 0]
    p(H)   = p_b * exp(-g0*(H-H_b)/(R_d*T_b))           [L_b == 0]
    rho    = p / (R_d * T)                              [simple dry mixture]
```

The exact sound-speed equation, ratio of specific heats, molecular-weight
variation, and physically meaningful `temperature_k` field at the 86 km
boundary MUST be established before accepting the final R-L contract.
Use source-consistent base pressures derived from the same constants; do
not independently round and re-seed each layer.

### 6.4 Upper 86–1,000 km extension

The upper region MUST NOT be modeled as simply “1500 K above 600 km,” nor
with a universal constant exponential pressure decay. The U.S. Standard
Atmosphere 1976 upper formulation includes:

1. A distinct **kinetic temperature** profile with prescribed transitions
   through roughly 86–91, 91–110, 110–120 and 120–1,000 km.
2. An asymptotic upper-temperature specification of `T_inf = 1000 K` for
   the reference solar conditions (USSA76 Table 2C, equation (31)); this is
   *not* a location/time/weather prediction.
3. Separate vertical number-density evolution for neutral species
   `N2`, `O`, `O2`, `Ar`, `He`, and `H`, with source-defined diffusion and
   composition assumptions. The first five are modeled over 86-1,000 km,
   while atomic H is defined only over 150-1,000 km; the output contract
   MUST expose that distinction rather than conflate undefined and zero.
4. Mass density derived from *species-resolved* number densities and masses;
   pressure/other derived properties only where the chosen closure is valid.
5. A carefully reviewed 86 km handoff preserving the source's own continuity
   conventions for density, relevant temperature measures, and species state.

A proposed conceptual species closure is

```text
    rho_total = sum_i( n_i * m_i )
    p_ideal   = k_B * T_kinetic * sum_i( n_i )
```

These expressions are *candidate derived quantities*, not an authorization
to replace the USSA76 diffusion equations or to use continuum acoustic
relations at arbitrarily high altitudes.

No model-independent exobase is assumed. Exobase height, local mean free
path, and particle collision statistics vary with the actual environment.

### 6.5 Upper-result semantics and EB5.1 bridge

An upper-atmosphere result MUST have its own fully documented representation
with at least:

- **kinetic temperature** (K);
- total mass density (kg/m³) and, where supported, total number density
  (particles/m³);
- a fixed explicitly ordered array or fields for the six USSA76 neutral
  species' number densities (particles/m³), **plus an explicit availability
  indicator** for each value. Atomic H is *unavailable* for 86 <= z < 150 km
  in the source definition; a stored numeric zero is a placeholder only when
  paired with an absent availability indicator;
- independently stated meaning/validity of any reported absolute pressure;
- an unambiguous model identity and domain available from the model
  descriptor or caller-selected context, rather than a hidden assumption.

The sealed four-field `bbtc_eb_atmosphere_sample_*_t` cannot be changed to
carry this richer information. The existing EB5.1 generic validator requires
**positive sound speed for positive density**, but upper-atmosphere kinetic
temperature does **not** by itself guarantee a physically meaningful local
continuum sound speed. Therefore:

- R-U MUST always be accessible through a **separate upper-result evaluator**.
- Converting R-U to the EB5.1 atmosphere provider MUST be a separately
  reviewed, explicitly applicable operation; no fabricated acoustic speed.
- Without established acoustic/continuum applicability, conversion SHALL
  return a documented status (proposed: `UNSUPPORTED_MODEL_OR_OPTION`)
  and leave output in exact all-zero state.
- In particular, altitude `>= 86 km` shall not automatically confer or deny
  continuum validity. Where aerodynamic applicability depends on a moving
  body's characteristic dimension `L`, the relevant flow-regime calculation
  belongs to a separate model requiring `L` and appropriate collision data.
- The candidate upper-result record MUST NOT be forced to invent a wind
  vector or carry CoH renderer-specific fields.
- An output field representing *unavailable* atomic H is neither a physical
  zero nor a reason to fail an otherwise valid 86-150 km upper query.
  Documentation and tests must distinguish unavailable, present-and-zero,
  present-and-positive, and unrepresentable results.

### 6.6 Precision, underflow, and classification

The three native floating families remain required. Very small densities,
partial pressures, or species populations in R-U may expose underflow or
loss of relative accuracy, especially in `float`; the contract must choose
and test an explicit policy instead of silently treating representational
zero as exact physical vacuum. If an exact/relative accuracy guarantee
cannot be maintained in a given family, return a documented numerical
status or a separately specified representability indicator rather than
publishing misleading values.

Published reference quantities and *calculated applicability* must be kept
separate. A positive finite R-U density is not proof that the continuum
assumptions of an external aerodynamic coefficient model remain valid.

## 7. Humidity and measured-state model: mandatory before CoH cutover

A standalone measured local-air model MUST eventually accept coincident:

- absolute thermodynamic temperature (K);
- **local absolute static pressure** (Pa), never station-adjusted sea-level
  pressure without explicit conversion;
- one unambiguous vapor specification (e.g. water-vapor partial pressure,
  or RH with stated saturation-over-liquid/ice convention);
- optional explicitly bounded composition fields.

Actual local pressure and temperature MUST NOT undergo a second, automatic
standard-atmosphere altitude correction. A measured state and a vertical
profile are separate queries with separate assumptions.

Candidate scientific references are ASHRAE 2025 Psychrometrics, IAPWS SeaAir
and the limited-range CIPM-2007 density equation. They are not interchangeable
or pre-approved merely because all concern humid air. The final humidity
contract must select equations, domains, saturation convention, acoustic
closure, reference checks, uncertainty policy, and copyright/licensing
provenance before implementation.

CoH's existing approximate humidity/pressure/temperature model may be used as
**behavioral inventory and regression inspiration**, but its proprietary
implementation must not be copied into BBTC. The BBTC model shall be an
independent implementation grounded in the governing physical sources.

## 8. Third-party model and data governance

The controlling BBTC license is `LICENSE.md`: **BBTC Source-Available License,
Version 1.0**. Any earlier description of BBTC as “BSD-licensed” is incorrect.

Before copying or bundling a third-party implementation, coefficients,
reference tables, generated datasets or substantial copyrighted material:

1. Record the exact upstream project, version/commit, author, citation,
   dataset/model revision, and source URI.
2. Record the applicable copyright/license/terms *for each kind of material*;
   a paper's availability does not grant rights to its accompanying code.
3. Check compatibility with BBTC's source-available terms and anticipated
   redistribution, including commercial and noncommercial uses.
4. Prefer clean, independently documented implementation of scientific
   equations when rights and reproducibility are clear; do not strip notices.
5. If terms are uncertain or incompatible, do not import the material. A
   separately licensed opt-in adapter may be considered only following
   explicit legal/licensing review.

For example, NRLMSIS-family models are worthwhile **scientific candidates**
for future time/geolocation/solar-activity variability, but their source,
coefficients and exact licensing need an independent review. No code or
coefficients from such models are authorized by this candidate.

The U.S. Standard Atmosphere 1976 is a U.S.-government publication whose
NASA record identifies public-use permission; that does not automatically
resolve the rights of unrelated downstream software packages reproducing it.

## 9. Proposed public API concepts (NOT ACCEPTED)

The initial public interface should be the smallest practical extension to
EB5.1. The following declarations sketch required semantics without freezing
file names, typedef layout, or exact parameter ordering. Future acceptance
MUST include equivalent complete declarations for `float`, `double`, and
`long double` with detailed Doxygen per type and function.

### 9.1 Lower-atmosphere direct evaluator

```c
/**
 * @brief Evaluate the dry USSA76 reference atmospheric state at a given
 *        geometric altitude using native double arithmetic.
 *
 * @details
 * This is a deterministic, offline, Earth-reference query. The height is
 * relative to the USSA76 mean-sea-level reference, not an arbitrary world
 * coordinate or a barometric altimeter setting. It neither reads weather
 * observations nor assumes humidity. It has no borrowed context, allocation,
 * global mutable state, or I/O. Its result is constrained by the accepted
 * model's physical and numerical domain.
 *
 * @param geometric_altitude_m Finite geometric height in metres; proposed
 *        valid closed interval [0, 86000].
 * @param out_sample Required complete EB5.1 sample destination. If nonnull,
 *        it is set to exact all-zero on failure and filled only on success.
 * @return BBTC_STATUS_SUCCESS if the source-consistent sample is valid;
 *         BBTC_STATUS_INVALID_ARGUMENT if out_sample is null;
 *         BBTC_STATUS_NAN_INPUT for NaN altitude;
 *         BBTC_STATUS_NONFINITE_INPUT for infinite altitude;
 *         BBTC_STATUS_OUTSIDE_DOMAIN for finite unsupported altitude;
 *         BBTC_STATUS_NUMERICAL_FAILURE if an otherwise valid computation
 *         cannot produce a representable, valid native result.
 *
 * @note The scientific output is a standard *reference*, not a current
 *       measured atmosphere. The exact 86 km acoustic policy must be
 *       certified before this declaration is accepted.
 *
 * @warning Proposal only; no compiled or published public symbol exists.
 */
bbtc_status_e
bbtc_eb_standard_atmosphere_1976_sample_double(
    double geometric_altitude_m,
    bbtc_eb_atmosphere_sample_double_t* out_sample
);
```

### 9.2 Upper-atmosphere result layout proposal

The following C23 layout is a **review sketch** and is not accepted, compiled,
ABI-stable or approved for immediate implementation. The rich result intentionally
excludes wind, conventional sound speed, and host-specific state. The explicit
species-availability mask prevents the model from presenting atomic H below
150 km as a known physical zero. `float` and `long double` must receive
separately documented native variants before acceptance.

```c
#include <stdint.h>

/**
 * @brief Upper-atmosphere constituent number-density availability flags.
 *
 * Each defined flag indicates that the corresponding number-density value
 * is defined by the selected USSA76 reference at the queried altitude.
 * An unset flag means "not defined by this model at this altitude", and
 * must never be interpreted as proof of physical absence of that species.
 *
 * @warning Design sketch; values and ABI are not yet accepted.
 */
typedef enum bbtc_eb_upper_species_e : uint8_t
{
    /** Molecular nitrogen number density is source-defined. */
    BBTC_EB_UPPER_SPECIES_N2 = 0x01,

    /** Atomic oxygen number density is source-defined. */
    BBTC_EB_UPPER_SPECIES_O  = 0x02,

    /** Molecular oxygen number density is source-defined. */
    BBTC_EB_UPPER_SPECIES_O2 = 0x04,

    /** Argon number density is source-defined. */
    BBTC_EB_UPPER_SPECIES_AR = 0x08,

    /** Helium number density is source-defined. */
    BBTC_EB_UPPER_SPECIES_HE = 0x10,

    /** Atomic hydrogen number density is source-defined (150-1000 km). */
    BBTC_EB_UPPER_SPECIES_H  = 0x20
} bbtc_eb_upper_species_e;

/**
 * @brief A computed native-double USSA76 upper-atmosphere neutral-gas state.
 *
 * @details
 * `kinetic_temperature_k` is the reference's kinetic temperature in K.
 * `mass_density_kg_per_m3` is the model's total neutral-gas mass density.
 * Each `number_density_*_per_m3` is in neutral particles per cubic metre.
 * The `available_species_mask` identifies source-defined constituent fields.
 * An unavailable field must contain exact zero solely as a storage convention.
 * It does not assert a physically zero species population.
 *
 * Below 150 km, the USSA76 atomic-hydrogen field is not source-defined.
 * All six fields are defined at and above 150 km, subject to numerical
 * representability. This record has no wind, acoustic speed or pressure
 * field; additional quantities require separately accepted closures.
 *
 * The caller owns this value. No allocation, pointer ownership, or cache
 * is implied. On API failure, every byte-accessible named field must be
 * set to its numeric zero; padding is not part of the value contract.
 *
 * @warning Design sketch, not an accepted ABI or public declaration.
 */
typedef struct bbtc_eb_upper_atmosphere_sample_double_t
{
    /** Native-double kinetic temperature in kelvin, strictly positive. */
    double kinetic_temperature_k;

    /** Total neutral-gas mass density in kg/m^3, nonnegative. */
    double mass_density_kg_per_m3;

    /** Molecular nitrogen N2 number density in particles/m^3. */
    double number_density_n2_per_m3;

    /** Atomic oxygen O number density in particles/m^3. */
    double number_density_o_per_m3;

    /** Molecular oxygen O2 number density in particles/m^3. */
    double number_density_o2_per_m3;

    /** Argon Ar number density in particles/m^3. */
    double number_density_ar_per_m3;

    /** Helium He number density in particles/m^3. */
    double number_density_he_per_m3;

    /**
     * Atomic hydrogen H number density in particles/m^3.
     * If the H-availability flag is unset, this field is exact zero only
     * by storage convention, not as an estimate of physical abundance.
     */
    double number_density_h_per_m3;

    /**
     * OR-ed BBTC_EB_UPPER_SPECIES_* flags identifying defined fields.
     * Source-defined does not imply physically exact or experimentally
     * measured; all values belong to the adopted USSA76 reference model.
     */
    uint8_t available_species_mask;
}
bbtc_eb_upper_atmosphere_sample_double_t;
```

### 9.3 Upper-atmosphere direct evaluator

```c
/**
 * @brief Evaluate the species-resolved USSA76 upper reference atmosphere.
 *
 * @details
 * Returns kinetic temperature, total neutral density, and independently
 * modeled neutral-species number densities. Does not invent a continuum
 * speed of sound or wind value. This query is independent of any host game,
 * time-varying weather service, or network connection.
 *
 * @param geometric_altitude_m Finite geometric height in metres; proposed
 *        valid closed interval [86000, 1000000].
 * @param out_sample Required, caller-owned rich upper-atmosphere result;
 *        exact zero on every failure if nonnull. Layout is still under review.
 * @return Existing BBTC status with the precedence specified in Section 10;
 *         numerical failures include unrepresentable species/mixture results.
 *
 * @warning Proposal only. The upper-result typedef is intentionally not
 *          declared until its units, ordering and representability contract
 *          have been accepted; this sketch is not compile-ready.
 */
bbtc_status_e
bbtc_eb_standard_atmosphere_1976_upper_sample_double(
    double geometric_altitude_m,
    bbtc_eb_upper_atmosphere_sample_double_t* out_sample
);
```

### 9.4 Precision family parity and adapters

The corresponding `_float` and `_long_double` functions and richer types
MUST be proposed and reviewed side by side in the acceptance-ready revision.
No implementation may compute float or long-double results by routing
through double. An atmosphere-provider adapter is separately required for
the supported continuum subset, with an **explicit altitude-from-position
mapping** and a borrowed immutable configuration. Binding into the existing
EB5.1 environment composition must preserve callback order and lifetimes.

Avoid a large public “model mode” enum whose members are not implemented.
Select a scientific model *explicitly* and do not invoke a hidden fallback.

## 10. Request validation and diagnostics

Proposed direct-evaluator precedence for a nonnull output:

1. Structural validation: required null pointer or invalid descriptor ->
   `BBTC_STATUS_INVALID_ARGUMENT`.
2. Any NaN among all numeric inputs -> `BBTC_STATUS_NAN_INPUT`.
3. Any infinity among all numeric inputs -> `BBTC_STATUS_NONFINITE_INPUT`.
4. Finite invalid configuration/physical contradictions -> appropriate
   `OUTSIDE_DOMAIN` or `INCONSISTENT_CONFIGURATION` as explicitly specified
   for that query.
5. Unsupported explicitly requested model/capability/physical conversion ->
   `UNSUPPORTED_MODEL_OR_OPTION`.
6. Invalid finite reference altitude -> `OUTSIDE_DOMAIN`.
7. Numerical failure/underflow/overflow beyond the model's representability
   contract -> `NUMERICAL_FAILURE`.
8. Fully validated success -> commit the complete sample atomically.

All nonnull outputs MUST be initialized to exact zero before inspection of
other arguments. Computations use local temporaries and publish only after
complete validation. On all failures, a nonnull output remains exactly zero.
No input-output aliasing is supported unless a later API explicitly states
otherwise. A missing externally provided data snapshot is an explicit
failure, not permission to perform a network fetch or silently use USSA76.

The acceptance-ready contract MUST provide a truth table for mixed errors,
including NaN with out-of-domain altitude, infinity with invalid humidity,
null output, incompatible model composition, inapplicable acoustic conversion,
and unrepresentable upper-atmosphere constituents.

## 11. Documentation and coding-style requirements

Every public type, enum, field, callback and function SHALL have *substantive*
Doxygen documenting purpose, SI units, coordinate/altitude convention,
scientific source/revision, ownership and lifetime, supported ranges,
physical approximation, numerical behavior, thread/reentrancy guarantees,
validation precedence, and failure-output state.

The implementation should also document the derivation and *meaning* of its
physical formulas, including:

- geopotential vs geometric altitude and the 86 km handoff;
- hydrostatic and diffusion equations and species ordering;
- kinetic vs molecular-scale temperature;
- closure assumptions when deriving pressure/density/acoustics;
- precision-dependent handling of tiny upper-altitude constituents;
- limits of fluid/continuum aerodynamics and appropriate flow regime;
- exactly which scientific data and constants were adopted, and from where.

Follow the owner's C23 style: four spaces, Allman braces, `snake_case`,
`*_t` typedefs, `*_e` enums, pointer-star alignment to type, traditional
header guards, approximately 110-character lines, and descriptive variables.
Avoid production function-generator macros and giant unreadable test modules.
Maintain C and C++ header interoperability and all three native families.

## 12. Independent reference verification and implementation gates

### Gate A — R-L, 0–86 km

- Independently extract source constants, lower-layer bases and reference
  output tables, recording *publication table/page identifiers*.
- Verify all layer boundaries, immediate `nextafter*` neighbors, interior
  points, 0 and 86 km, and consistency of the handoff interpretation.
- Verify sample closure, monotonic constraints only where scientifically
  justified, and precisely defined tolerance per native family.
- Verify no hidden altitude axis, silent clamp, weather/network I/O, or
  pressure double-correction.
- Verify provider adapter + explicit calm/nonzero wind composition through
  sealed EB5.1 interfaces.

### Gate B — R-U, 86–1,000 km

- Independently extract upper-temperature segments, constituent diffusion
  equations, species constants, and reference table oracles.
- Validate the 86 km overlap, 91/110/120 km segment boundaries and 1,000 km
  upper domain, as well as nearby representable values.
- Validate per-species and total mass density; reject physically inconsistent
  closure or unrepresentable values according to the accepted policy.
- Validate output-zeroing, deterministic repeated/out-of-order queries, and
  explicit failure of an inappropriate EB5.1 acoustic conversion.
- Confirm that very low density is not silently equated with exact vacuum.

### Universal verification

Both gates require normal GCC, strict GCC, strict Clang, AddressSanitizer,
UndefinedBehaviorSanitizer, public C23 and C++ consumers, strict warnings,
no accidental new public symbols, and independent oracles. Passing a test
suite cannot certify an unreviewed scientific assumption or expand a model's
validity domain.

Source-only numerical code SHALL make no runtime network call. Tests MUST
not depend on internet access. Optional external adapters, if developed,
are tested in a separately identified integration suite with controlled
fixtures and explicit opt-in.

## 13. Contract acceptance and version control

1. Keep V1, V2 and V3 under `docs/design/candidates/` as **working
   artifacts**. No candidate is authoritative merely because it is in Git.
2. Review unresolved R-L acoustic semantics, *proposed* upper sample layout,
   upper numerical representability, science oracles, and function naming
   before acceptance.
3. Append an acceptance-ready EB5.2 section to
   `docs/design/BBTC_EXTERNAL_BALLISTICS_DESIGN_CONTRACT.md` while preserving
   earlier accepted text. The master document remains authoritative.
4. Acceptance happens only through an explicit reviewed commit, annotated
   acceptance tag, push, and remote verification. No EB5.1 tag moves.
5. Implement **Gate A** first, then **Gate B**, each with its own test evidence,
   without falsely declaring EB5.2 complete after a lower-only gate.
6. Require the separately certified humidity-aware capability, default wind
   policy and host regression checks before CoH physical atmosphere cutover.

## 14. Scientific and code-source ledger

These are design/research inputs; they are not all approved runtime modules:

1. NOAA/NASA/USAF (1976), *U.S. Standard Atmosphere, 1976*,
   NASA-TM-X-74335 / NOAA-S/T-76-1562:
   https://ntrs.nasa.gov/citations/19770009539
   Primary 0–1,000 km standard, including separate upper-region temperature
   and individual neutral-gas species laws. NASA identifies public use.
2. NOAA public copy of source document:
   https://www.ngdc.noaa.gov/stp/space-weather/online-publications/miscellaneous/us-standard-atmosphere-1976/us-standard-atmosphere_st76-1562_noaa.pdf
   Verify exact table/page references when building independent oracles.
3. ITU-R P.835-7 (2024), *Reference standard atmospheres*:
   https://www.itu.int/rec/R-REC-P.835-7-202408-I/en
   Supplemental profile and altitude reference; do not silently substitute
   its seasonal profiles for USSA76.
4. ASHRAE, *2025 Handbook—Fundamentals*, Chapter 1, *Psychrometrics*:
   https://handbook.ashrae.org/Handbooks/F25/SI/F25_Ch01/F25_Ch01_si.aspx
   Candidate definitions for measured moist-air follow-up.
5. IAPWS, SeaAir humid-air guidance:
   https://iapws.org/technical-guidance/release/SeaAir
   Candidate advanced thermodynamic closure; not automatically adopted.
6. NRLMSIS empirical upper atmosphere, JB2008 and DTM:
   Future comparison and possible optional input-driven capabilities;
   independently review algorithm, coefficients, accuracy and license.
7. BBTC repository `LICENSE.md`, Version 1.0:
   https://github.com/BMAGS6/BBTC/blob/35067532c3382dd7899c843a9a6d35c9a0a24509/LICENSE.md
   Project-specific licensing authority. Do not refer to BBTC as BSD-licensed.
8. EB5.1 sealed implementation / accepted cumulative contract:
   https://github.com/BMAGS6/BBTC/commit/35067532c3382dd7899c843a9a6d35c9a0a24509
   Preserve its atmosphere-provider and sample contracts.

---

## V3 acceptance blockers / tracked questions

- **A1:** Source-extract and verify the complete lower-region constants,
  molecular-scale vs kinetic temperature treatment, sound-speed validity,
  and independent reference oracles before declaring exact calculations.
- **A2:** Independently review the proposed named-field layout plus species-
  availability mask, confirm absence semantics below 150 km, and specify the
  precision-dependent failure policy and all three native record families.
- **A3:** Specify the exact R-U equations and integration/approximation strategy
  from the primary standard, with source table and section identifiers.
- **A4:** Review and freeze the lower and upper API naming, precise
  diagnostics/precedence tables, and provider adapter lifetime/configuration.
- **A5:** Confirm evidence and attribution sufficiency for any bundled
  scientific constants/tables, and any third-party dependency licenses.

**This V3 is a technical review candidate, not an accepted contract or a
license to begin production implementation.**
