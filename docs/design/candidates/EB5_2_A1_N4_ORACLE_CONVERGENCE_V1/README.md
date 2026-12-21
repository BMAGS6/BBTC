# BBTC EB5.2 — A1-N4 Oracle Precision Convergence V1

> **Research only. Not independent interval certification, production C
> acceptance, a global ULP bound, or approval of the A1-N5 tolerance draft.**

## Scope and provenance

This checkpoint is intended to follow commit `b5648dbe98f335ad250b150e7a1bc19f294859df`
on `rewrite/eb5_2_standalone_atmosphere_contract_v1`. The 12 `(native family,
quantity, exact-native hexadecimal input)` witnesses come directly from the
project owner's Arch Linux second-seed dense-holdout **overall** maxima.

The original pilot's `independent_model.py` is a 110-working-digit `Decimal`
scientific oracle. This checkpoint compares that **unchanged** published oracle
against a separate *precision-parameterized expression of the same accepted
D01–D09 formula*, at 80, 110, 160 and 220 decimal working digits. It does not
claim independence of the underlying mathematical algorithm. The previous
pilot's source SHA-256 is checked before import. Source rounding, libm behavior,
physical atmospheric variability and the production C ABI remain different
questions, not resolved by this experiment.

The test catalog is a frozen, deduplicated union of:

- 12 error-witness labels derived from the Arch second-seed report, including
  two different quantities sharing the same exact long-double input;
- 36 exact-native sides of the six internal geopotential layer transitions,
  across binary32, binary64 and x87-style 64-bit-significand families;
- 39 nominal Table 8 geometric-height knots (13 per native family);
- the domain landmarks `0`, `80000`, `86000` metres, per family.

After deduplication the V1 case inventory is **89 distinct `(family,z)`
inputs**. All layer choices are made from the mathematically exact represented
native input using `(R-Hb)*z >= R*Hb`. Native inputs are never converted
through Python binary64.

**Important hexadecimal witness subtlety:** `0xa7f7fffffffffffp-43` is the
native x87 predecessor of **86,000 m** (about
`85999.9999999999998863 m`), not the exact endpoint. Similarly
`0x280a00000000001p-41` is just above 82,000 m. These distinction matter
when interpreting boundary and interpolation-knot effects.

## Computation and interpretation

`run_convergence.py` computes the accepted dry USSA76 lower-region formula
at four `Decimal` working precisions, with the existing nominal printed
constants and accepted 80–86 km linear molecular-mass interpolation.
For each of four outputs, it measures the difference from the 220-digit
calculation in the **output's native-binade ULP units**, and separately
measures relative differences. It also compares the unchanged published
pilot's 110-digit results with the new 220-digit values.

The provisional **reference stability screening criterion** is a maximum
relative difference no greater than `1e-90` between 110- and 220-digit
results at these sampled points. This criterion merely detects insufficient
reference precision for subsequent native-ULP experiments; it is **not** an
approved numerical tolerance for the C evaluator or a scientifically certified
bound on the `Decimal` transcendental implementations.

Observed stability cannot detect shared mathematical-model errors or all
possible transcendental-function defects. A separate interval or alternative
algorithm cross-check remains required before claiming certified global
accuracy. No `threshold_fma` evaluator source is read, instrumented or changed
by this checkpoint.

## Run without writing inside the repository

From the BBTC repo root:

```sh
PKG=docs/design/candidates/EB5_2_A1_N4_ORACLE_CONVERGENCE_V1
(cd "$PKG" && sha256sum --check SHA256SUMS)
(cd "$PKG" && PYTHONDONTWRITEBYTECODE=1 python3 test_convergence.py)
(cd "$PKG" && PYTHONDONTWRITEBYTECODE=1 python3 run_convergence.py)
```

The runner prints `CASE,...` CSV records to stdout and emits a final screen
pass/fail line. To preserve a machine-specific report, redirect its stdout
to a user-owned path **outside** the repository, and separately hash the log.
All computations use the Python standard library; no C compilers are needed
for this particular reference-precision experiment. Python 3.11+ is
recommended.

## What to do after V1

1. Review the empirical precision stability, published-pilot consistency,
   boundary ownership and logged provenance.
2. Investigate the C23 V3 *intermediate arithmetic* for the 71-km geopotential
   cutoff, the 11-km cutoff, and the 80–86 km interpolation knots using
   read-only source instrumentation in temporary copies.
3. Compare both C compilers' `-O0` and `-O2` outputs **at the same witnesses**.
   The earlier witness extraction selected a first-max record, so identical
   maxima may have been arbitrarily assigned to Clang `-O0`.
4. Examine source-base native rounding, FMA geopotential offsets and
   `log1p`/`exp`/`sqrt` behavior before proposing any A1-N5 limits.

Do not rewrite the published V3, historical pilot or dense holdout packages,
and do not modify accepted D01–D09 / P01–P10 policy records.
