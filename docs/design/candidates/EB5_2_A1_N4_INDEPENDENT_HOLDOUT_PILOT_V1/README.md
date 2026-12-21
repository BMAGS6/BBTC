# BBTC EB5.2 — A1-N4 Independent Full-Output Holdout Pilot V1

> **RESEARCH-ONLY PILOT; NOT AN ACCEPTED C23 IMPLEMENTATION, NUMERICAL ERROR
> BOUND, PRODUCTION SUPPORT POLICY OR AUTHORITATIVE CONTRACT.**
>
> Prepared 2026-12-20 against branch
> `rewrite/eb5_2_standalone_atmosphere_contract_v1`, baseline
> `c73d4abb76d14263398749e59b8c9485261aa1f3`.
> The existing A1-N3 platform policies P01–P10 remain **proposed**, pending
> explicit project-owner approval. A1-N2D scientific decisions D01–D09 are
> already accepted. This package **does not modify** either document.

## 1. Purpose and independence boundary

A1-N3 established exact layer classification and a potential native-precision
fast path. That is not a test of temperature, pressure, density or formal speed
of sound. This pilot begins A1-N4 by comparing all four outputs of the
**unchanged** V3 `threshold_fma` research evaluator to a **new** high-precision
scientific oracle. It does not install the evaluator in production BBTC.

This experiment intentionally does **not** import V3's earlier Python oracle,
layer-base pressure literals, stress-case generator, or reported pressure
values. The new oracle integrates nominal USSA76 hydrostatic layers directly
from sea-level constants using Python `Decimal` with 110 working digits.
All already-represented native inputs are passed to the oracle as exact
`fractions.Fraction` values, recovered from C hexadecimal float strings.

The previously committed V3 9,300-vector stress CSV is used **only as an
exclusion list for random input collisions**. Its numerical answers are NEVER
used as reference values. Targeted boundary and Table 8 knot cases may overlap
historical runs by design; these are marked **regression cases**, not fresh
holdout observations. No source file or reference report is edited.

## 2. Accepted scientific model reproduced independently

The accepted A1-N2D D01–D09 model is the dry lower region of *U.S. Standard
Atmosphere, 1976*, with an explicit BBTC convention for geometric Table 8
molecular-mass interpolation:

- Exact native geometric input `z` in metres on `[0, 86,000]`.
- Effective radius `R0 = 6,356,766 m`; geopotential height
  `H(z) = R0*z/(R0+z)`.
- Six internal geopotential layer transitions in metres:
  `11,000; 20,000; 32,000; 47,000; 51,000; 71,000`.
- Exact-input layer choice at each transition by the integer/rational
  inequality `(R0 - Hb)*z >= R0*Hb`; the new layer owns equality.
- Nominal constants: `g0 = 9.80665 m/s²`, `M0 = 28.9644 kg/kmol`,
  `R* = 8314.32 J/(kmol K)`, sea-level `T0 = 288.15 K`, `p0 = 101325 Pa`,
  and formal `gamma = 1.40`.
- Seven molecular-temperature lapse rates (K/m):
  `-0.0065, 0, +0.001, +0.0028, 0, -0.0028, -0.002`.
- Molecular-scale temperature `Tm = Tb + L*(H-Hb)`; fixed layer-base states
  are obtained independently by integrating every prior layer.
- Hydrostatic `p = pb * exp[-G*(H-Hb)/Tb]` for `L=0`, else
  `p = pb * exp[-(G/L)*ln(Tm/Tb)]`, with `G = g0*M0/R*`.
- Density is `rho = p*M0/(R*Tm)`, **not** a kinetic-temperature denominator.
- Kinetic temperature is `Tkin = q(z)*Tm`; for `z < 80,000 m`, `q=1`.
  For 80–86 km, `q` is the **accepted geometric piecewise-linear 13-knot**
  Table 8 convention, including the exact nominal `q(86,000)=0.999579`.
- Formal sound speed is `a = sqrt(gamma*R*Tm/M0)`. This is a mathematical
  coefficient at high altitude, not a guarantee of continuum acoustics.

These are **nominal standard-atmosphere calculations**, not measured daily
weather. The future combined A1/A2 dispatcher belongs to A2 at exactly 86 km,
but the direct A1 research evaluator includes that endpoint.

### What the oracle does *not* establish

110-digit Decimal is high precision, **not a certified interval oracle**.
The transcendental functions and final rounding still require independent
analytical scrutiny before any global ULP guarantees. A1-N4 pilot results are
finite observations and must not silently become public numerical tolerances.

## 3. Independent input catalog

`run_holdout.py` uses a newly chosen SHA-256-based deterministic seed with a
stratified input distribution. The eight strata are bounded by the **exact
rational geometric transitions** plus 80 and 86 km. Each of the three tested
native precision families receives **60 novel interior values per stratum**.
Each rational candidate is rounded to the declared *p*-bit binary format by
an independently implemented integer ties-to-even algorithm. The nearest
representable neighbors are generated with special handling at powers of two
where the predecessor spacing is half the successor spacing.

Per run, the catalog contains **1,728 unique (family, exact-input) cases**:

- **1,440 newly seeded random cases** (480 per family), explicitly checked to
  be absent from the committed V3 stress input inventory.
- **288 targeted regression cases** spanning six layer thresholds and their
  two immediate neighbors on either side, all 13 Table 8 knots and neighbors,
  sea level, 80 km, 86 km, and additional landmarks. Some deliberately match
  previously studied values; they are not characterized as "unseen".

The catalog has this stable SHA-256 of its canonical text representation:

`577f1e18e48dd3acb30cf7765e487227e3f90123025107454212bc53aae06d07`

Do not change the seed, precision family or scientific decisions in this
versioned package without creating a **new** research version and documenting
which reference results must be regenerated.

### Quantization and source of ULP measurements

The runner never sends a decimal approximation of a native `long double`
input through Python binary64. It uses exact `0x...p...` text with
`strtof/strtod/strtold` at the C boundary and verifies the native ABI is the
previously studied 24/53/64-bit significand model. All four C outputs are
emitted with `%a` or `%La`, parsed back into exact rational values, and
compared with the 110-digit Decimal reference.

The reported ULP statistic is

`abs(native_output - ideal_decimal) / 2**(floor(log2(native_output))-(p-1))`.

This specifies the scale using the observed **positive normal output's**
binade; it is a numerical-error metric, **not** a guarantee of correctly
rounded results. Absolute error and relative error are reported separately.
The previous V3 per-family screening values are **printed only as nonbinding
screening flags**. `screen_exceed=0` does not approve the screening value as a
formal tolerance or prove the maximum across the whole domain.

## 4. Files

| File | Responsibility |
|---|---|
| `README.md` | Scientific scope, exact definitions, independence, limitations |
| `independent_model.py` | Completely new `Decimal` implementation of A1 ideal equations |
| `run_holdout.py` | Independent case creation, exact binary parsing/quantization, V3 compilation, output analysis |
| `test_holdout.py` | Test separate rounding, boundary, catalog and endpoint invariants |
| `SHA256SUMS` | SHA-256 fingerprints for the four files above (not a signature) |

The package must be installed as a **sibling** of the already committed V3
research directory and the original `EB5_2_A1_3_STRESS_V1/` CSV, under
`docs/design/candidates/` in BBTC. It reads but never modifies them.

## 5. How to execute

Requirements: Python 3.11+ (for `Decimal.ln/exp`, `zip(strict=True)`), GCC,
Clang, C23, POSIX-compatible host and native radix-two float ABI
24/53/64 with 4/8/16-byte storage. Strict compiler warnings and these exact
V3 flags are used:

`-std=c23 -O0/-O2 -Wall -Wextra -Wpedantic -Werror -fno-fast-math -ffp-contract=off`

Inside this package directory:

```bash
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 test_holdout.py
PYTHONDONTWRITEBYTECODE=1 python3 run_holdout.py
```

The runner checks every entry in the **unchanged V3 `SHA256SUMS` manifest**
before compiling its three original `threshold_fma/evaluator_*.c` files and
the original driver; C executables exist only in an automatically deleted
temporary folder. It runs the driver self-test and ABI profile before
sending any inputs, and checks every returned status and output.

No network, external package downloads, Git changes or writes to any
existing project file are performed. Normal output may be redirected to a
log outside the repository for later inspection.

## 6. Local author-side pilot (not a production claim)

On a Debian x86-64 toolchain with GCC 14.2 and Clang 17, the following passed
in each GCC/Clang × `-O0`/`-O2` configuration:

- 1,728 native-altitude requests and all four output quantities per request.
- The previously committed V3 driver self-tests and required ABI profile.
- Exactly the same independent source/model and catalog fingerprint.
- All outputs finite and positive; none exceeded the existing **provisional**
  screening limits, but the limits remain **UNACCEPTED**.

Representative per-precision observed maxima in output ULP across those four
builds (Tkin, p, rho, formal a):

| Family | Tkin | p | rho | a |
|---|---:|---:|---:|---:|
| `float` | 2.196 | 7.230 | 6.348 | 1.114 |
| `double` | 1.613 | 9.482 | 4.989 | 1.376 |
| `long double` | 1.428 | 6.725 | 6.431 | 0.991 |

These maxima are **observations**, not certified worst cases. Compare your
own results and report differences for investigation; never hard-code these
numbers as accepted expectations for another C library/compiler target.

## 7. Acceptance boundaries / remaining work

This pilot does **not** formally close A1-N3. P01–P10 are still awaiting
project-owner approval, and even after approval their scope is initial
qualification, not automatic production support. Next A1-N4 work includes:

1. Review and explicitly accept/amend P01–P10 as an initial *target/failure
   strategy*, preserving a versioned acceptance record.
2. Expand independent holdouts to all required numerical/status edge cases,
   include a second fresh seed and per-layer error distributions, verify
   input parsing and output precision across toolchains.
3. Evaluate full four-output continuity near every boundary, 80–86 km knot,
   and the direct 86 km endpoint; source-precision A1/A2 jumps remain a
   distinct category and do not count as native floating-point ULP error.
4. Audit floating-environment flags (`FENV_ACCESS` where relevant), and
   formally qualify supported build profiles before A1-N5.
5. Only after independent holdout and analytical error review consider
   numerical budget acceptance and implementation integration into BBTC.

## 8. Source and project provenance

- USSA76: COESA/NOAA/NASA/USAF, *U.S. Standard Atmosphere, 1976*, NASA-TM-X-74335.
  <https://ntrs.nasa.gov/citations/19770009539>
- BBTC scientific acceptance:
  `EB5_2_A1_N2D_SCIENTIFIC_MODEL_DECISIONS_ACCEPTED_V1.md`.
- BBTC initial platform policy draft:
  `EB5_2_A1_N3_INITIAL_PLATFORM_SUPPORT_POLICY_DRAFT_V1.md`.
- Unmodified V3 reference program:
  `EB5_2_A1_3_CORRECTED_EVALUATOR_V3/`.
- Historical stress *input-only exclusion catalog*:
  `EB5_2_A1_3_STRESS_V1/stress_reference.csv`.
- Baseline Git HEAD:
  `c73d4abb76d14263398749e59b8c9485261aa1f3`.

**No ballistic projectile optimization is implemented here.** This package
computes only a fixed historical atmospheric reference profile for scientific
software qualification.
