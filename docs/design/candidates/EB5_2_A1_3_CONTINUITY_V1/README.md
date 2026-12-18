# EB5.2 A1.3 — Exact-Boundary Continuity Audit V1

**Research-only, not production BBTC and not contract acceptance.**

## Purpose

Determine whether native lower-atmosphere evaluator outputs show *additional*
finite-precision jumps when crossing the exact mathematical boundaries defined
in `EB5_2_A1_3_BOUNDARY_RULE_V1`. The existing 9,300-case stress study
characterizes broad accuracy; this audit focuses on the one-representable-step
transition on either side of each internal geopotential layer boundary.

The audit compares V1, V2 `log_ratio`, and V2 `boundary_bases` under GCC and
Clang with `-O0` and `-O2`. The original C23 files are **read-only**; compiler
outputs go into temporary directories. C23 digit separators, macro constants,
Allman style, and the tested precision-specific implementations are preserved.

## Requirements

- GCC and Clang supporting `-std=c23`, the same native floating-point ABI used
  when generating the committed scientific and boundary evidence.
- Python 3 standard library; no additional packages or network requests.
- All committed sibling research directories with their original manifests:
  `EB5_2_A1_ORACLE_V1`, `EB5_2_A1_NATIVE_PRECISION_V1`,
  `EB5_2_A1_3_NATIVE_EVALUATOR_V1`, `EB5_2_A1_3_NATIVE_EVALUATOR_V2`,
  `EB5_2_A1_3_STRESS_V1`, and `EB5_2_A1_3_BOUNDARY_RULE_V1`.

## Usage

```bash
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 audit_continuity.py --write
PYTHONDONTWRITEBYTECODE=1 python3 audit_continuity.py --verify
```

The `--write` mode fails if the evidence already exists, preventing accidental
overwriting. `--verify` regenerates and compares its contents byte for byte.

The `continuity_summary.csv` holds 864 rows: 3 algorithms × 2 compilers × 2
optimization levels × 3 precision families × 6 boundaries × 4 outputs.
Every row represents seven historical neighbor cases plus the exact
predecessor/first-on-or-above-boundary pair, totaling nine observations.

## Interpretation: a jump residual is NOT a raw output jump

The mathematically continuous model changes with altitude; adjacent C native
inputs almost never represent the *same* physical altitude. The appropriate
additional numerical jump diagnostic is:

```text
(C_after - C_before) - (reference_after - reference_before)
```

The report expresses its magnitude in ULP of the right-hand C output and as
a relative fraction of the reference at that altitude. It also counts upward
pressure/density transitions, which are suspicious but may be attributable to
rounding at adjacent representable values rather than physical discontinuity.

This is a **diagnostic dataset**, not a source-uncertainty model, a performance
benchmark, or a preapproved accuracy threshold. The original evaluators still
use a rounded-geopotential layer decision, so exact-input semantics are **not
implemented by this package**; any classification errors remain visible in
previous boundary evidence.

## Scientific provenance

The underlying numerical oracle implements the *U.S. Standard Atmosphere,
1976* lower-region equations and tables, with an explicitly BBTC-proposed
piecewise-linear molecular-weight interpolation from 80 to 86 km. Its
70-digit nominal calculations are not 70-digit physical measurements.

No official EB5.2 design contract, production source, or accepted tolerance is
modified or created by this package.

Run `PYTHONDONTWRITEBYTECODE=1 python3 test_continuity.py` to verify report
completeness and explicitly surface any nonmonotonic boundary behavior. The
script reports such events as **REVIEW REQUIRED**, not as silent successes.
See `REVIEW_NOTES.md` for the initial local experimental findings.
