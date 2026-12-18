# BBTC EB5.2 — A1.3 native output rounding-floor audit V1

**Status:** research-only, *not* accepted atmospheric implementation tolerance.

## Purpose

The existing A1 native-precision package has identified 414 exact **input**
altitudes (404 inside the lower model's supported domain). Its Decimal oracle
has independently calculated four physical outputs at those exact values.

This package measures the **irreducible representational error** incurred when
an ideal real-valued output is rounded to the native output family's binary
significand. It does not run BBTC, derive its atmospheric equations, or claim to
measure the error of `expf`, `exp`, `expl`, `pow`, or other mathematical functions.

## Inputs, unchanged

From the sibling directory `../EB5_2_A1_NATIVE_PRECISION_V1`:

- `precision_profile.csv` — C-derived radix, mantissa and exponent metadata.
- `native_reference.csv` — exact-input Decimal reference states and domain flags.

Both are committed checkpoint evidence from A1.2. This package **never edits**
them. It uses the committed 42-digit reference outputs as input, which are
sufficient to determine the nearest binary representation of these normal
values. This is not a source-data precision or atmospheric uncertainty claim.

## Run from this directory

```sh
PYTHONDONTWRITEBYTECODE=1 python3 analyze_rounding.py --write
PYTHONDONTWRITEBYTECODE=1 python3 analyze_rounding.py --verify
PYTHONDONTWRITEBYTECODE=1 python3 test_rounding.py
```

The first command creates `rounding_floor.csv` and deliberately refuses to
overwrite it. Subsequent commands do not modify existing files.

The output contains 12 rows (3 C families × 4 outputs) with the maximum
absolute error measured in **units in the last place (ULPs)**, the maximum
relative error, and the source case exhibiting the worst ULP rounding error.
For any ideal real number rounded to nearest-even in a normal binary format,
the representational error is bounded by 0.5 ULP at the input exponent.

## Scientific and engineering limitations

1. These results quantify only *output representability*, not the C algorithm.
2. The existing A1 Oracle and its historical constants remain under review;
   high Decimal precision is not physical accuracy.
3. The results assume **round to nearest, ties to even** for the final output.
4. A1 lower-model outputs are positive, finite, and normal in all three
   current families; future vacuum, upper-atmosphere underflow, subnormal, or
   nonbinary platforms need distinct evidence.
5. `float`, `double`, and `long double` must be compared to their own rounded
   oracle values. Never convert the extended-precision result through double.
6. The format parameters come from the C-generated profile; no binary128
   claim is made about 16-byte `long double` storage.
7. Actual implementation tolerances must cover computation, math-library
   variation, layer selection, and scientifically justified reference limits.
   They cannot be frozen by this rounding analysis alone.

See `ACCEPTANCE_POLICY_PROPOSAL.md` for the proposed next gates.
