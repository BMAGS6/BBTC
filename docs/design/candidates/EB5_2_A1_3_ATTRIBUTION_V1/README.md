# EB5.2 A1.3 — Numerical stage-attribution research V1

> **Experimental research only.** This package does not modify BBTC's public
> C23 interface, sealed EB5.1 implementation, existing evaluator source files,
> or accepted design contract. It does not establish universal error bounds.

## Purpose

Our verified lower-atmosphere evaluator V1 and V2 fixed-boundary experiment
produce different native floating-point results. Before trying more algorithms,
we must determine *where measurable error first appears*. This package traces
**seven intermediate quantities** in **unchanged V1 and V2 fixed-boundary
implementations** and compares them with the original independent USSA76 A1
70-digit Decimal scientific oracle, evaluated at the **exact native binary**
altitude used by the corresponding C function.

It tests both GCC and Clang at `-O0` and `-O2` on all three floating-point
families: **8 candidate/compiler/optimization builds**. This run selects **698
supported cases per family**, **2,094 cases per build** from the original
9,300-input stress suite (all 620 center anchors, plus the native neighbors
around layer transitions, molecular-weight knots, and one previously identified
troublesome interior sample). These are diagnostic sampling choices, not a new
acceptance domain.

## How the source is instrumented

`trace_attribution.py` verifies the **committed source `SHA256SUMS` manifests**,
reads the evaluator files, and copies their contents into temporary directories.
A single `fprintf(stderr,...)` is inserted in each copied evaluator function
**after** `*out_sample = result;`, when all atmosphere arithmetic is complete.
The C23 source's original digit separators, macros, unbraced conditionals,
array layouts, function signatures, and scientific documentation are kept.

**For each build, the script compares the original program's entire stdout
byte-for-byte with the instrumented program's stdout.** Any difference aborts
the run. The stderr trace records the native `%a`/`%La` values of the seven
stages; `float` is promoted to `double` only for `%a` formatting, which exactly
preserves its binary value. The verified native hexadecimal decoder is reused
for the subsequent high-precision Decimal comparison. The script validates
the C floating-point ABI against the previously recorded profile and preserves
the normal rounding environment.

### Seven traced stages

| Stage | Physical meaning |
|---|---|
| `geopotential_altitude_m` | Geopotential conversion of the exact binary geometric altitude |
| `base_temperature_k` | Selected layer's molecular-scale base temperature |
| `base_pressure_pa` | Selected layer's base pressure |
| `molecular_temperature_k` | Molecular-scale temperature at input altitude |
| `weight_ratio` | Table 8 M/M0 correction (proposed linear interpolation) |
| `pressure_pa` | Final pressure |
| `density_kg_per_m3` | Final lower-atmosphere density |

**Important boundary distinction:** If native-rounded geopotential altitude
selects a different layer from the ideal Decimal calculation, base-state
values refer to different physical layer bases. Such cases are reported in
`layer_selection.csv` and excluded **only from base-temperature/base-pressure
stage statistics**. Other stages are compared normally. This avoids falsely
interpreting a layer-selection difference as astronomically large numerical
arithmetic error.

## Files

| File | Role |
|---|---|
| `trace_attribution.py` | Read-only upstream verification; temporary source instrumentation, compiler builds, independent high-precision error measurement |
| `test_attribution.py` | Separate structural audit of both generated reports |
| `README.md` | Methods, applicability and use |
| `REVIEW_NOTES.md` | Findings, remaining risks, next experiment |
| `SHA256SUMS` | Checksums of those four source/docs files; generated CSVs excluded |
| `attribution_summary.csv` | **Generated**, 168 stage-wise maximum-error summaries |
| `layer_selection.csv` | **Generated**, 24 boundary-selection summaries |

## Verification

Run from inside this directory, with the original `EB5_2_A1_ORACLE_V1`,
`EB5_2_A1_NATIVE_PRECISION_V1`, `EB5_2_A1_3_NATIVE_EVALUATOR_V1`,
`EB5_2_A1_3_NATIVE_EVALUATOR_V2`, and `EB5_2_A1_3_STRESS_V1` directories
alongside it:

```sh
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 trace_attribution.py --write
PYTHONDONTWRITEBYTECODE=1 python3 trace_attribution.py --verify
PYTHONDONTWRITEBYTECODE=1 python3 test_attribution.py
```

`--write` creates both reports only when **neither exists**; run `--verify`
afterwards. Builds happen entirely in OS temporary directories. The script
requires Python 3.10+, a C23-capable GCC and Clang, matching native ABI,
and no external Python package or network.

The result is **observational numerical stage accuracy**, not proof of causal
responsibility, an error guarantee over all altitudes, or a statement about the
physical precision of the U.S. Standard Atmosphere 1976.
