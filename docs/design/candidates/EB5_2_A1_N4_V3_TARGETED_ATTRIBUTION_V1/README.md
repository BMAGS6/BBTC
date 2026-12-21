# BBTC EB5.2 — A1-N4 V3 Targeted Numerical Stage Attribution V1

> **RESEARCH ONLY.** This is not production C23 A1, an accepted tolerance,
> an independently certified interval proof, or a causal error decomposition.
> Earlier research, accepted science D01–D09, and platform policy P01–P10
> are preserved without modification.

## Why this experiment exists — and why it is bounded

After publishing the A1-N4 dense second-seed holdout at `b5648db` and
reference-convergence study at `4999f13`, the remaining question is whether
measured 1–10 ULP output discrepancies contain a source/algorithm defect,
particularly near geopotential layer cuts and 80–86 km Table 8 knots.
This package stops at *one* targeted intermediate-stage investigation.
It neither changes the evaluator nor seeks lower ULPs for their own sake.

The existing `EB5_2_A1_3_ATTRIBUTION_V1` package examined previous V1/V2
implementations. This study examines the *unchanged V3 `threshold_fma`*
implementation, at the 89 distinct exact-native inputs **already frozen**
in `EB5_2_A1_N4_ORACLE_CONVERGENCE_V1`, including 12 witness labels
(11 unique native family/altitude witness pairs), 36 layer-cut neighbors,
39 mass-knot labels, and domain landmarks. No new randomized inputs.

## Procedure

1. Check fingerprints for the published convergence input catalog and all
   original V3 sources using their immutable `SHA256SUMS` manifest; pin
   the evaluator, public experimental header and driver against known SHA-256.
2. Import the original convergence catalog, which itself verifies the earlier
   published independent mathematical oracle.
3. Produce a **temporary copy** of each V3 C23 source and append a `fprintf`
   trace **after** `*out_sample = result;` and before successful return.
   Original source files are NEVER modified or overwritten.
4. Build original and traced C23 executables for GCC/Clang × `-O0`/`-O2`,
   with the original `-fno-fast-math -ffp-contract=off` controls.
   Run the original driver self-tests and verify native ABI profiles.
5. Evaluate identical exact binary inputs with original and traced versions.
   Assert stdout is byte-for-byte identical, output fields match traces
   exactly, selected layers match rational cutoffs, and all traces exist.
6. Compute nominal scientific stage references at 220 Decimal working digits
   and compare their *final four outputs* against the separately written
   220-digit convergence evaluator (reference expression cross-check).
7. Print full witness diagnostics and per-build/per-family stage maximum
   observed ULP errors. `dh_m` uses **absolute metres** instead of a
   misleading output-binade ULP near zero.

The nine traced stages are: base molecular temperature, base pressure,
relative geopotential offset `dh_m`, molecular temperature, molecular
mass ratio, pressure, density, kinetic temperature, and formal sound speed.
The base pressure is compared with the independently integrated *ideal*
layer base, not an unrounded reinterpretation of the native C literal.

### What the error numbers mean

- They are finite **observed** stage discrepancies for exact native inputs.
- For positive stages, ULP uses the binade of the **native stage value**.
- `STAGE` entries select the largest ULP within each
  `(compiler,opt,family,stage)`; signed `dh_m` selects largest absolute
  difference in metres. `absolute_error_at_witness` refers to that selected
  case, **not** necessarily the maximum absolute error over the entire sample.
- `WITNESS` entries expose stage errors at the already identified worst cases.
- Byte-identical final stdout shows tracing did not perturb reported outputs
  *for these inputs on these builds*. It is not a general compiler proof.
- Correlated stage errors do **not** apportion causality between `fma`,
  `log1p`, `exp`, `sqrt`, or downstream multiplication. This experiment may
  identify a suspect but does not provide a counterfactual intervention.
- Neither 220-digit convergence nor repeated Decimal expressions establish
  certified global error bounds; supported `libm` accuracy remains conditional.

## Reproduce from BBTC repository root

```sh
PKG=docs/design/candidates/EB5_2_A1_N4_V3_TARGETED_ATTRIBUTION_V1
(
    cd "$PKG" || exit 1
    sha256sum --check SHA256SUMS
    PYTHONDONTWRITEBYTECODE=1 python3 test_targeted_attribution.py
)
(
    cd "$PKG" || exit 1
    PYTHONDONTWRITEBYTECODE=1 python3 run_targeted_attribution.py
)
```

Requires Python 3.11+, GCC and Clang supporting `-std=c23`, Linux x86-64
with compatible binary32/binary64/x87 64-significand-bit `long double`,
and an appropriate C runtime/libm. All generated binaries and injected
source copies live in automatically deleted temporary directories. Capture
stdout into an **outside-repository** file for local evidence.

## Explicit stopping and escalation rule

If the stage study passes without changes to original outputs, reveals no
wrong-layer selection and no clear defect, record the key observations
and proceed to A1-N4 **qualification evidence closure**, then A1-N5
acceptance review. Do not generate another algorithm candidate because of
an aesthetically unsatisfying ULP maximum.

Escalate only for a newly demonstrated correctness failure, unstable source
reference, unexpected compiler/ABI behavior, or an unmet explicit requirement.
Remaining production work (fenv audit, sanitizers, exceptional inputs,
platform support, and status/API integration) must be closed or scoped as
acceptance limitations independently from this diagnostic experiment.
