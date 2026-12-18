# EB5.2 A1.3 — Exact-Native Boundary Rule Audit V1

**Research-only package.** This does not modify production BBTC or accept a
model contract. It tests how geopotential layer transitions should be selected
when the public altitude input is already rounded to native `float`, `double`,
or `long double`.

## Inputs and dependencies

- Python 3 standard library (including `fractions` and `decimal`).
- C23 GCC and Clang; `FE_TONEAREST` and binary native floating-point types.
- Previously committed sibling file:
  `../EB5_2_A1_3_STRESS_V1/stress_reference.csv` (9,300 exact native vectors).
- No external Python packages, remote services, network calls, or BBTC library
  linkage. Temporary C executables are created outside the repository.

## Quick verification

From this directory:

```sh
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 analyze_boundaries.py --verify
PYTHONDONTWRITEBYTECODE=1 python3 test_boundaries.py
PYTHONDONTWRITEBYTECODE=1 python3 run_sanitizers.py
```

`--write` regenerates the three checked-in CSV reports. Prefer `--verify` for
review because it fails if the regenerated files differ by even one byte.
The source manifest excludes those CSVs intentionally; their exact bytes are
checked via regeneration instead. The SHA256SUMS file does not hash itself.
The earlier stress CSV is additionally pinned to its published SHA-256 within
`analyze_boundaries.py`, ensuring the same input set is used.

## Mathematical method

The USSA76 effective geopotential Earth radius and layer bases are treated as
**nominal exact decimal integers** in metres. For each base altitude `H_b`,
the exact geometric boundary is the rational number

    z_b = R_e * H_b / (R_e - H_b).

The independent Python oracle uses integer `Fraction` comparisons, not Python
`float`. A dedicated documented C23 program uses strtof/strtod/strtold,
computes the original rounded-native `H(z)`, and reports the selected layer.
Hexadecimal `%a` / `%La` values are parsed back to exact rationals; they are
never demoted to binary64. Native bit widths are probed rather than assumed.

The precision-specific transition is proven to be the **first native
representable geometric altitude greater than or equal to exact `z_b`**;
its predecessor is strictly below. This is distinct from *rounding `z_b` to
nearest*. The exact rule can be implemented by validated ceiling thresholds,
not by an unguarded approximate native `H(z)` comparison.

## Output files

- `boundary_thresholds.csv`: 18 threshold proofs for six boundaries × three
  native types, including exact geometric numerator/denominator and two
  adjacent native hexadecimal inputs.
- `boundary_cases.csv`: 126 per-boundary adversarial native input cases.
- `stress_layer_summary.csv`: 12 test summaries across GCC/Clang ×
  `-O0`/`-O2` × native floating-point family, each covering 3,100 inputs.
- `BOUNDARY_POLICY_PROPOSAL.md`: suggested semantics and acceptance caveats.
- `run_sanitizers.py`: GCC/Clang ASan and UBSan, 9,300 inputs each, with
  byte-for-byte comparison against each compiler's uninstrumented probe.

## Acceptance limitations

- This is a **boundary-selection** audit, not a proof that computed physical
  quantities are continuous, physically accurate, or within accepted ULP
  limits. Those questions still require independent review.
- Boundary coefficients are derived from source equations, not directly
  measured atmospheric observations.
- Exactly correct behavior is demonstrated on tested binary formats and
  values; the production algorithm requires portability and acceptance review.
- The probe deliberately uses C23 digit separators, separate native floating
  arithmetic, and extensively documented functions.
