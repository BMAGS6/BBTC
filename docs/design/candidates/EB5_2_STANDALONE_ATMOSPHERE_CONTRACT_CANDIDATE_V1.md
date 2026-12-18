# BBTC EB5.2 — Standalone Atmosphere: Design Contract Candidate V1

> **Status: UNACCEPTED DESIGN CANDIDATE — REVIEW REQUIRED.**
>
> Prepared: 2026-12-16. Parent: the remotely sealed EB5.1 implementation,
> commit `35067532c3382dd7899c843a9a6d35c9a0a24509`, annotated tag
> `eb5.1-implemented-20261214`. Working-design branch:
> `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
>
> This document is a *proposal*. It introduces **no accepted interface**, no
> implementation, no scientific-model certification, no release tag, and no
> permission to change accepted B4/B5/EB5.1 semantics. Any `MUST` below is a
> requirement **only if and when** this candidate is explicitly accepted.

## 1. Objective and non-goals

EB5.2 shall deliver a **BBTC-owned, offline, deterministic, documented reference
atmosphere**. It shall evaluate atmospheric thermodynamic/acoustic properties
without a game application, meteorological service, graphical display, network,
file I/O, or mutable process-global model state. The implementation shall be
usable by a standalone future command-line tool and by an arbitrary application.

The built-in model shall use the existing EB5.1 atmosphere-provider interface
and, when coupled to a suitable wind provider, its optional environment
composition/B5 bridge. It shall preserve all sealed sample, diagnostic,
transactional, ownership, and native-precision rules.

**Out of scope for the first dry-reference implementation:** real-time weather
forecasting; geolocation lookups; geodetic datum conversion; atmospheric
chemistry simulation; boundary-layer turbulence; gust prediction; refractivity;
planetary or arbitrary-planet atmosphere laws; high-altitude kinetic theory;
changing the project's existing aerodynamic, trajectory, or integrator APIs.
These may be researched as separately versioned optional modules.

**Critical distinction:** A reproducible *reference atmosphere* is not a
measurement of actual local weather. A model cannot manufacture the true
pressure, temperature, or humidity from altitude alone. Documentation and API
names shall not claim observational accuracy for idealized reference values.

## 2. Dependency and compatibility invariants (must not regress)

1. No changes to `bbtc_eb_atmosphere_sample_{float,double,long_double}_t`:
   `temperature_k`, `absolute_pressure_pa`, `air_density_kg_per_m3`, and
   `speed_of_sound_m_per_s`, in their existing order and native scalar types.
2. No changes to the accepted atmosphere-provider function signatures,
   callback count, borrowed context, or zero-on-failure contracts.
3. No changes to B4/B5 sample semantics or the ordered atmosphere-before-wind
   composition. Wind remains independent of thermodynamics and is still sampled
   in a vacuum according to EB5.1.
4. No implicit choice of `x`, `y`, or `z` as a vertical axis. The built-in
   atmosphere's primary scientific evaluator shall accept *altitude explicitly*;
   a position-to-altitude adapter, if supplied, must state the transform.
5. No host, CoH, rendering, UI, file, network, runtime allocation, or weather
   dependency in the numerical kernel. No hidden mutable global model state.
6. Three **independent native implementations** or rigorously typed shared
   source patterns: `float`, `double`, and `long double`. No intermediate
   conversion through `double` for the other families.
7. Public APIs use existing `bbtc_status_e` codes, with the precise semantics
   and diagnostic precedence specified in the accepted contract; no silent
   clamping, repair, or extrapolation across an invalid model domain.
8. A returned sample on success must satisfy the existing EB5.1 sample
   validator **and** the stronger physical closure of the *selected* model.
   The generic EB5.1 validator must not be strengthened.

## 3. Model taxonomy and scope of acceptance

**Tier R — deterministic reference (EB5.2 required initial implementation):**
An independent dry-air, Earth reference atmosphere with altitude-dependent
pressure, temperature, density, and sound speed. Proposed governing reference:
*U.S. Standard Atmosphere, 1976* (USSA76), implemented over its well-mixed,
continuum-based lower-atmosphere region only. The reference requires no weather
inputs. It shall be version-identified in documentation and tests.

**Tier M — observed/measured local thermodynamic state (design requirement):**
Given coincident measured absolute pressure, dry-bulb temperature, and a
well-defined water-vapor representation, derive the **local** air state using
an independently specified moist-air equation. Altitude is metadata or an
input to a separately specified vertical extrapolation; it must not cause a
second pressure correction. Moist-air implementation is a mandatory downstream
checkpoint *before any CoH default physical-atmosphere cutover*, but is **not
implicitly certified** by completing Tier R.

**Tier P — an explicitly calibrated vertical profile (later design review):**
Compute a height-varying physical profile only if the model supplies a stated
lapse/temperature profile, reference altitude, pressure anchoring, gravity
assumptions, and hydrostatic closure. A single surface observation does not
uniquely identify a weather column. If calibration is not supported for a
selected model, return `UNSUPPORTED_MODEL_OR_OPTION` rather than silently
substituting the USSA76 column.

**Tier D — external observed or reanalysis data (future adapter):**
ERA5, radiosonde, and other trusted datasets may ultimately populate the
existing EB5.1 provider through a caller-owned snapshot. No network or data
format dependency is required in BBTC's core. Model provenance, timestamp,
uncertainty, and datum information should belong to configuration or metadata,
not the sealed four-field sample.

**Review decision D1:** Should Tier M be implemented in the same EB5.2 milestone
as Tier R, or accepted as a separately tagged EB5.3 milestone? Either choice
must preserve the *pre-CoH-cutover humidity requirement*. The recommendation is
to seal **Tier R first**, with the Tier M contract developed in parallel and
accepted separately, rather than allowing an unvalidated humidity approximation
to block a well-tested reference model indefinitely.

## 4. Proposed reference mathematics — Tier R

### 4.1 Source and altitude

Normative candidate reference: NOAA/NASA/USAF, *U.S. Standard Atmosphere, 1976*,
NOAA-S/T-76-1562 / NASA-TM-X-74335. In the lower, well-mixed atmosphere, use
its documented dry, perfect-gas hydrostatic layers. Proposed first supported
**geometric altitude** is **0 through 86,000 metres**, subject to confirming
the exact upper boundary, physical output definition and reference tables
before acceptance. This is a *reference atmosphere range*, **not** a promise
that an arbitrary real atmosphere is accurately predicted to 86 km.

Do not confuse:

- **Geometric altitude** `z_m`: geometric separation in metres from the
  reference model's mean sea-level surface; **not** automatically a world-space
  `y`, geodetic ellipsoid height, pressure altitude, or aircraft indicated
  altitude.
- **Geopotential altitude** `h_m`: gravity-potential-equivalent height used
  to integrate the standard hydrostatic model. For the standard's chosen
  effective Earth radius `r_ref_m`, the candidate relation is
  `h = r_ref * z / (r_ref + z)`. The constant and any inverse mapping must be
  taken from the selected authoritative publication.
- **Weather-station height**: a reported physical location that may use a
  geoid or local datum; converting that into this model's `z_m` is an explicit
  adapter problem, never an implicit assumption.

The numerical API should select one accepted altitude convention per function
(e.g. `_at_geometric_altitude_*`); alternatively, distinct named functions may
support both. Avoid an unlabeled scalar `altitude` whose reference is unclear.

### 4.2 Thermodynamic and hydrostatic relations

Below the stated upper limit, use the published layer base geopotential
heights, lapse rates, temperatures, pressures, mean molecular mass and physical
constants. For a layer with base `h_b`, `T_b`, `p_b`, and lapse `L`, write
`dh = h - h_b`, `T = T_b + L*dh` and integrate hydrostatic equilibrium:

- **Nonzero lapse:** `p = p_b * (T_b / T)^(g0 / (R_d * L))`.
- **Isothermal:** `p = p_b * exp(-g0 * dh / (R_d*T_b))`.
- **Dry density:** `rho = p / (R_d*T)`.
- **Dry ideal-gas sound speed:** `a = sqrt(gamma_d * R_d*T)`.

The signs are intentional: negative lapse gives positive pressure exponent
in the standard troposphere after simplification. Define all constants,
units, rounding conventions and layer transition ownership from the source;
do not silently use compiler/library defaults as model constants. Avoid
independent rounding of intermediate layer bases, which could introduce
artificial discontinuities.

Use the actual source constants, not copied unsourced web-calculator values.
A preliminary sanity anchor is the standard zero-altitude state
`T = 288.15 K`, `p = 101325 Pa` (reference, not measured weather).

### 4.3 Continuity, extreme cases, and numerical stability

- Evaluate exactly at every layer boundary and immediately below/above it
  using `nextafterf`, `nextafter`, or `nextafterl` in the matching family.
- Require physically reasonable continuity of temperature and pressure;
  use tolerances justified by precision and source reference tables. Do not
  demand cross-platform bitwise identity of `pow`, `exp`, or `sqrt`.
- Treat finite out-of-range altitude as `OUTSIDE_DOMAIN`. No clamping or
  undocumented extrapolation. NaN anywhere takes precedence over infinity.
- Reject a mathematically finite input that cannot yield a finite,
  physically admissible output with a suitable numerical status rather than
  publishing partial fields.
- Reject inability to represent/model a physical result in a family's native
  precision; no silent downward conversion via `double`.
- A dry reference profile does not become exact vacuum at an arbitrary
  altitude. Its outputs are constrained by its actual model domain.

**Review decision D2:** Freeze the precise domain and table values only after
a source-to-test independent extraction. The candidate 0–86 km domain may be
narrowed if acoustic or composition approximations lose applicability.

## 5. Measured moist-air state — Tier M scientific requirements

A moist-air model must make the difference between *measured physical inputs*
and *reference atmosphere output* explicit.

### 5.1 Input semantics

Prefer exactly one primary representation of water content per evaluation,
initially **relative humidity** `0 <= RH <= 1` or **water-vapor partial
pressure** in pascals; distinct named constructors/functions are safer than
an untagged union or fields with ambiguous precedence. Dew point may follow
as a distinct conversion function after subfreezing conventions are defined.

Required coincident inputs are:

- Absolute dry-bulb thermodynamic temperature in kelvin (`T > 0`).
- **Absolute local static pressure** in pascals (`p > 0` for a gas state);
  never confuse with sea-level-reduced pressure, altimeter setting or gauge
  pressure. If `p = 0` is supported, the physics and humidity meaning of vacuum
  must be specified separately.
- Water-vapor representation (dimensionless RH or pascal partial pressure),
  together with saturation-over-liquid/ice conventions, temperature and
  applicable enhancement factors.
- Optional composition parameter, such as CO2 mole fraction, only after its
  supported range, defaults, and effect on closure are specified.

Altitudes, datums, geolocation and meteorological timestamps are **not**
necessary to compute the thermodynamic state when local `T`, `p`, and water
content are already known. At a later tier, altitude can anchor a profile;
it must not cause recalculation of the same measured `p` from a standard column.

### 5.2 Closure and accuracy claim

For an initial transparent ideal-mixture approximation (not an accepted final
metrology claim), total density may be written
`rho = (p - e)/(R_d*T) + e/(R_v*T)` where `e` is vapor partial pressure.
A physically consistent sound-speed law must use an appropriate mixture
thermodynamic response; it must **not** blindly insert moist density into a
fixed dry-air `gamma = 1.4` relation.

Candidate scientific references for later explicit selection:

- **ASHRAE Handbook — Fundamentals (2025), Chapter 1, Psychrometrics:**
  humidity definitions, saturation and enhancement factors, ideal-mixture
  equations, and reference numerical data.
- **IAPWS G8-10 SeaAir formulation:** detailed Helmholtz free-energy based
  moist-air properties including sound speed; published applicable range
  `193 K <= T <= 473 K`, `p <= 5 MPa`, RH from 0% to 100% (see source
  restrictions and substance/equilibrium assumptions).
- **CIPM-2007:** important density comparison in its recommended narrower
  metrology conditions, not a general-purpose all-altitude/moist-air
  sound-speed oracle. It must not be extrapolated without an explicit contract.

A model must state whether it is an engineering approximation, a verified
thermodynamic reference calculation, or a physically constrained estimate.
The precision of arithmetic alone does **not** establish atmospheric accuracy.

**Review decision D3:** Select and validate the moisture closure separately;
in particular, test the saturation-over-ice convention at subfreezing
conditions and the region where vapor saturation pressure approaches or
exceeds total pressure. No implicit `RH = 0` for an unknown humidity input.

## 6. Proposed software API design boundaries (names not frozen)

Proposed independent public concepts:

1. **Direct standard-atmosphere evaluator** accepting altitude in clearly
   named units/reference and returning one existing `bbtc_eb_atmosphere_sample_*_t`.
   No callback/context needed for basic point queries; the function is pure
   with respect to public state.
2. **Immutable configuration snapshot** containing a model identifier and
   explicit altitude datum/transform for optional position/time adaptation.
   If a model needs no configuration, do not invent ownership complexity.
3. **EB5.1 provider adapter** whose context borrows an immutable snapshot;
   the adapter maps active-frame `position_world_m` to the model's reference
   altitude using an explicit origin and unit-up direction (or a separately
   validated coordinate transform). Its output is exactly the existing sample.
4. **Baseline wind selection** that permits a documented deterministic calm
   wind (`0,0,0` in active-frame m/s) and an explicit caller-provided wind
   provider; wind is not built into the atmospheric thermodynamic sample.
5. **Optional B5 composition binding** of standalone atmosphere + selected
   wind, retaining every EB5.1 borrowed-lifetime, fail-closed, and
   callback-order rule. Copying or moving the model snapshot or composition
   requires re-binding when its address is stored as context.

All public precision families should have parallel naming, documentation,
parameter ordering, field names, error behavior and tests. Public headers
must remain valid from C23 and C++ consumers. Private helpers belong under
`src/` or `tests/`, never be added to the umbrella public header.

**Review decision D4:** Choose the *smallest* precise API that supports a
simple height query and a valid EB5.1 adapter. Do not prematurely ship
multi-mode configuration records with unused switches. A brief API sketch
is needed in Contract Candidate V2 before accepting public declarations.

## 7. Validation, diagnostics and transactional output

The eventual contract shall specify complete-record precedence explicitly,
following the accepted BBTC pattern:

1. Required null pointers / structurally invalid descriptors;
2. any NaN across *all* relevant numeric inputs;
3. any infinity across *all* relevant numeric inputs;
4. physical-domain and consistency errors;
5. supported-range or unsupported-model errors;
6. numerical evaluation errors, where applicable;
7. successful sample validation and publication.

Existing `bbtc_status_e` values are reused. The distinction between
`OUTSIDE_DOMAIN`, `INCONSISTENT_CONFIGURATION`, and
`UNSUPPORTED_MODEL_OR_OPTION` must be frozen with detailed examples in V2.
If an output pointer is provided, return an **exact zeroed sample** on every
failure unless an explicitly justified exception is accepted. Compute into a
local temporary, validate the entire result, and publish only on success.

No undocumented fallback: if user measurement, humidity, or calibration inputs
are invalid, do not replace them with sea-level defaults, an arbitrary
universal humidity, or a standard-altitude estimate.

## 8. Documentation standards — acceptance requirements

Every public type, enumeration, function and parameter shall have meaningful
Doxygen, not merely a restatement of its identifier. Each API must document:

- purpose and physical interpretation; units and coordinate frame/datum;
- valid ranges, model selection and precise failure statuses;
- temperature/pressure/humidity meaning and assumptions;
- ownership, borrowing, aliasing, mutability and lifetime;
- deterministic behavior, repeated/out-of-order sampling and thread safety;
- cross-field consistency, source citations, standard revision and limitations;
- output-zeroing, transactional publication and numeric exception handling;
- native precision, use of `long double`, and absence of cross-family
  conversions or implicit default weather;
- at least one scientifically relevant usage example per model family,
  using realistic inputs and explicitly not claiming live-weather accuracy.

Production C must follow the owner's coding style: C23, four-space
indentation, Allman braces, `snake_case`, descriptive names, pointer
alignment to the left, approximately 110-character line targets, traditional
header guards, and explanatory Doxygen and numerical comments. Avoid
large control-flow-generating macros. Tests should be split into clear
independent files per native precision when that improves readability.

## 9. Test and verification matrix

**Reference-science oracles** must be derived from the normative publication,
its tables, or separate high-trust implementations, not by invoking BBTC's
own function to generate its expected result. Record exact provenance,
units, conversion, rounding and numerical tolerance for each oracle.

Required tests after API/equation selection:

- Every published layer base and interior representative altitude;
- altitude 0, exact upper/lower domain boundary, and immediate neighbors;
- negative altitude and out-of-range altitude (unless explicitly supported);
- monotonic pressure/density in a physically appropriate reference region;
- positive finite temperature/density/pressure/speed of sound on success;
- NaN and infinities in each input, including mixed precedence fixtures;
- exact output-zeroing and no partial publication on failure;
- baseline calm-wind binding and nonzero wind-provider composition;
- adapter evaluation at nontrivial signed position with an explicitly
  declared non-Y-up axis; repeated/out-of-order simulation times;
- native `float`, `double`, `long double` reference values and nextafter
  neighbors without intermediate demotion;
- C23 compilation, public-header C++ compilation, link/consumer test;
- determinism under repeated calls with unchanged snapshots;
- as applicable, frost point, saturation over liquid/ice, RH = 0 and RH = 1,
  measured-vs-profile pressure separation, and validity-range edge cases.

Repeat the existing five repository gates: **normal GCC, strict GCC, strict
Clang, AddressSanitizer and UndefinedBehaviorSanitizer**. Each gate must build
all registered tests; the test count may increase only with documented new
registrations. A clean source/index state and `git diff --check` are required
before certification. No public API, accepted contract or tag is changed
implicitly by passing a test suite.

## 10. Acceptance, versioning, and Git discipline

- **V1:** review scientific scope, model choice, datum/height conventions,
  moisture milestone split, and API minimum; record proposed answers to D1–D4.
- **V2:** provide exact complete public C23 declarations for all three scalar
  families, normative physical constants, layer table, supported domains,
  status-precedence truth tables, and independent numerical fixtures.
- **Acceptance:** append or cross-reference the accepted technical contract
  within `docs/design/BBTC_EXTERNAL_BALLISTICS_DESIGN_CONTRACT.md` under a
  clearly accepted EB5.2 section; commit, annotate, push, and verify acceptance
  separately from implementation.
- **Implementation:** only after acceptance; commit comprehensively documented
  production and test changes, then verify all five gates and tag a separate
  implementation milestone. Do not move either EB5.1 tag.
- **Host cutover:** not permitted simply because dry Tier R passes. The
  humidity-aware Tier M, appropriate baseline wind behavior, and relevant
  integration checks must also be independently accepted and validated.

## 11. Scientific source ledger and source limitations

These are authoritative **candidates for normative adoption**, not a blanket
assertion that every one of their equations is already verified in BBTC.

1. NOAA/NASA/USAF (1976), *U.S. Standard Atmosphere, 1976*,
   NOAA-S/T-76-1562 / NASA-TM-X-74335.
   https://ntrs.nasa.gov/search.jsp?R=19770009539
   Lower-atmosphere hydrostatic reference and tabulated values; large-altitude
   extensions are not automatically included in the Tier R implementation.
2. ITU-R P.835-7 (approved 2024-08-26), *Reference atmospheres*.
   https://www.itu.int/rec/R-REC-P.835-7-202408-I/en
   Potential additional global/seasonal temperature, pressure and vapor
   profiles. Different profile models must not be silently mixed into USSA76.
3. ASHRAE (2025), *Handbook—Fundamentals*, Chapter 1, *Psychrometrics*.
   https://handbook.ashrae.org/Handbooks/F25/SI/F25_Ch01/F25_Ch01_si.aspx
   Definitions and candidate thermodynamic correlations for measured moist air.
4. IAPWS, *Guideline on an Equation of State for Humid Air in Contact with
   Seawater and Ice*, guideline G8-10.
   https://iapws.org/technical-guidance/release/SeaAir
   More comprehensive moist-air thermodynamics and acoustic properties, but
   substantially more complex than a local ideal-mixture approximation.
5. CIPM-2007 revised moist-air density formula (Picard et al., 2008), for
   narrow recommended metrology conditions; use only as an appropriately
   qualified comparison, not a generic full-atmosphere model.
   https://www.nist.gov/system/files/documents/calibrations/CIPM-2007.pdf

**Source-processing safeguard:** Freeze equations, constants and test values
only after checking primary-source versions and recording passage/table
locations. Do not use the illustrative equations in this V1 as certified
reference-oracle data without independent review.

---

**V1 review checklist:** D1 humidity milestone split; D2 dry-reference
altitude domain and air-composition assumptions; D3 moist-air closure and
cold-weather conventions; D4 minimal public API, coordinate adapter, and
baseline wind binding. No CMake or source implementation should begin until
an accepted V2/V3 contract resolves those decisions.
