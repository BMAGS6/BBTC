# EB5.2 A1.3 — Corrected Native Boundary and FMA-Offset Research V3

**Status:** experimental, not a BBTC API or an accepted physical/numerical contract.

## Purpose

This version tests a small, mathematically motivated correction to the previously
committed USSA76 lower-atmosphere evaluator. It keeps the same source-derived
layer-base pressure/temperature tables and molecular-weight interpolation as
V2 `boundary_bases`, changing only (a) layer selection, and optionally (b) how
the *local* geopotential distance `H(z)-H_b` is calculated.

The source and output files in the earlier V1/V2 research checkpoints MUST
remain unmodified. This experiment contains a complete isolated C23 evaluator
but is not installed into `src/`, does not modify master design contracts,
and performs no network activity or external code downloads.

### Tested strategies

- `threshold_only`: select each layer using an upward-rounded exact geometric
  transition; retain the earlier native `H(z)-H_b` subtraction.
- `threshold_fma`: use the same exact-input layer selection, then calculate
  the *local* `H(z)-H_b` using a fused multiply-add (FMA) to avoid subtracting
  two large, almost-equal rounded geopotential altitudes.

Both use source-derived **fixed** layer-base temperatures and pressures, not
history-dependent integration. The third-party U.S. Standard Atmosphere 1976
formulas and coefficients are cited in the existing A1 source ledger.

### Mathematical derivation

Let geometric altitude be `z`, effective Earth geopotential radius `R`, and
geopotential layer base `Hb`. Under the USSA76 coordinate convention,

    H(z) = R*z/(R+z)

    H(z) - Hb = ((R-Hb)*z - R*Hb)/(R+z).

The latter identity is exact. The `threshold_fma` implementation evaluates
its numerator as `fma(R-Hb, z, -(R*Hb))` using the actual native `fmaf`,
`fma`, or `fmal`. The `R*Hb` product is itself computed in that same native
family; for `float` it can round. This is *not* a guarantee of correctly
rounded `H-Hb`. Scientific accuracy is measured independently, not assumed.

For each source-defined internal geopotential boundary `Hb`, the exact
geometric transition altitude is

    z_transition = R*Hb/(R-Hb).

The native threshold is the smallest representable `z` greater than or equal
to the exact mathematical transition. This is proved independently by the
previously accepted research **boundary audit** using integer rational
arithmetic, not computed from a rounded `H(z)`. At exact equality the new
layer is chosen. The reference is the already-represented native input.

### Scientific equations remain unchanged

For a layer with base pressure `P_b`, molecular-scale base temperature `T_b`,
gradient `L`, and local geopotential distance `dH`:

    T_m = T_b + L*dH
    p   = P_b * exp(-G*dH/T_b)                when L = 0
    p   = P_b * exp((-G/L)*log1p(L*dH/T_b))  when L != 0
    G   = g_0 * M_0 / R_star
    rho = p*M_0/(R_star*T_m)
    T_kinetic = T_m * (M(z)/M_0)
    a_formal = sqrt(gamma * R_star * T_m / M_0)

The Table 8 molecular mass ratio uses the existing proposed linear
interpolation in geometric altitude between 80 and 86 km. Formally calculated
acoustics do not establish continuum-flow applicability at high altitude.

### Native ABI and portability limitation

For this *research candidate*, `float` must use radix 2 and a 24-bit
significand (4 bytes), `double` radix 2 and a 53-bit significand (8 bytes),
and `long double` radix 2 and a 64-bit significand (16-byte storage, commonly
x86 extended precision). C23 `static_assert` guards enforce these traits.
The hexadecimal ceilings in source are **not** valid on an arbitrary different
C implementation (such as binary128 `long double`). Before production, replace
the hard-coded family-specific thresholds with a provably correct portable
comparison or validated format-dispatched thresholds. No change of rounding
mode or `-ffast-math` is supported in this experiment.

## Contents

- `threshold_only/evaluator_{float,double,long_double}.c` — exact boundary
  classification control experiment.
- `threshold_fma/evaluator_{float,double,long_double}.c` — proposed correction.
- `evaluator.h`, `evaluator_driver.c` — original V2 experiment interfaces and
  hexadecimal input/output protocol, reused unchanged.
- `benchmark_corrected.py` — independently sourced 9,300-input accuracy and
  exact boundary continuity comparisons, GCC/Clang × `-O0`/`-O2`.
- `test_corrected.py` — evidence inventory, no-overflow, monotonicity reporting,
  and historical pressure-step checks.
- `run_sanitizers.py` — C23 driver self-tests + all 9,300 stress inputs under
  GCC/Clang AddressSanitizer and UndefinedBehaviorSanitizer (8 combinations).
- `SHA256SUMS` — source/document integrity manifest (not generated CSV output).
- `accuracy_summary.csv`, `fma_pairwise.csv`, `boundary_continuity.csv` —
  regenerated research reports, checked byte-for-byte by `--verify`.

## Run from the research directory

After source-integrity verification, with the earlier source directories
installed as peers:

```bash
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 benchmark_corrected.py --verify
PYTHONDONTWRITEBYTECODE=1 python3 test_corrected.py
PYTHONDONTWRITEBYTECODE=1 python3 run_sanitizers.py
```

`--write` is only for **first-time creation** of outputs. It refuses to
replace an existing report; use `--verify` afterward. Local binary output and
all compiler artifacts are placed in temporary directories.

**No numerical accuracy tolerance is accepted by this research.** Values are
measured against independently generated nominal-source values. Validating an
algorithm at tested points does not prove global monotonicity, bitwise
portability, or correctness of the upper atmosphere / 86 km handoff.
