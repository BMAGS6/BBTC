# A1.3 expanded numerical stress — preliminary review

**Status: reproducible scientific research; not an accepted EB5.2 tolerance.**

## First local measurements

Reference environment: Linux x86_64, GCC/Clang with 24-bit `float`, 53-bit
`double`, and 64-bit significand extended `long double`. Results are from the
**9,300 input stress suite**, unlike the earlier 414-vector experiment. The
maximum errors below are observed maxima across temperature, pressure,
density, and formal sound-speed coefficient; GCC/Clang at `-O0` and `-O2`.

| Native family | V1 baseline | V2 `log_ratio` | V2 `boundary_bases` |
|---|---:|---:|---:|
| `float` | 27.68 ULP | 35.79 ULP | 21.68 ULP |
| `double` | 37.90 ULP | 52.07 ULP | 19.32 ULP |
| `long double` | 21.60 ULP | 33.60 ULP | 24.60 ULP |

The 414-vector preliminary maxima were smaller or equal; **new inputs exposed
new worst cases**. Fixed boundaries continue to improve the worst observed
`float` and `double` error, and still regress the worst `long double` error.

## Pointwise error, not just maxima

Summing across two compilers, two optimizations, and all four outputs:

| Variant | Precision | Better than V1 | Worse than V1 | Same error |
|---|---|---:|---:|---:|
| `log_ratio` | `float` | 4,268 | 13,624 | 31,612 |
| `log_ratio` | `double` | 1,040 | 18,204 | 30,260 |
| `log_ratio` | `long double` | 4,548 | 14,060 | 30,896 |
| `boundary_bases` | `float` | 16,444 | 4,860 | 28,200 |
| `boundary_bases` | `double` | 27,560 | 3,664 | 18,280 |
| `boundary_bases` | `long double` | 12,276 | 8,552 | 28,676 |

These totals count each native input/output/compiler configuration separately.
They are NOT 49,504 independently sampled atmospheric locations per family;
the same geometric locations recur across configurations and outputs. Equal
cases include temperature/acoustic computations where the competing algorithm
shares the same operations.

**Interpretation:** Fixed-boundary evaluation offers strong evidence of
improvement for `float` and `double` and often helps `long double`, but its
extended-precision worst case is worse. Log-ratio accumulation looks inferior
in both worst-error and pointwise comparisons and should remain a documented
negative control, not a leading production approach.

## Verified structural properties

- All 12 GCC/Clang/optimization/strategy builds passed their original C
  failure-contract self-tests and 9,300 status checks each.
- Each build produced exactly 9,282 valid positive atmospheric states and
  18 deliberately outside-domain, exact-zero failed states.
- Geometric 250-m grid: all variants returned strictly decreasing pressure
  and density, for all three native families.
- Both generated benchmark CSVs are deterministically reproducible on the
  same compiler/ABI/libm configuration.
- New C23 input parser passed GCC/Clang AddressSanitizer and UBSan (four runs,
  9,300 exact native inputs each).
- The existing evaluator V1/V2 sources were read and compiled **unchanged**;
  their original checksums protect against unreviewed algorithm edits.

## Outstanding analytical risks

1. **Layer-boundary continuity:** C family rounding may select a different
   layer at neighboring representable geometric altitudes, particularly near
   a converted geopotential boundary. Explicitly quantify jumps in physical
   outputs, rather than accepting only correct broad-domain statuses.
2. **Extended precision:** `long double` accuracy might be dominated by a
   particular combination of source-rounded constants, geometric conversion,
   near-boundary subtraction, or libm exponentials. Investigate per-stage
   residuals before replacing any algorithm.
3. **Reference-model numerical conditioning:** All comparisons share the
   same historical nominal constants and proposed Table 8 interpolation.
   They are not tests of physical accuracy against real atmospheric data.
4. **Cross-platform contracts:** Current results apply to this observed ABI,
   compiler set, optimization flags, and math library; performance or ULP
   counts are not universal guarantees.
5. **Tolerance design:** The stress harness uses a 0.1% gross alarm only.
   Appropriate family/quantity-specific production limits remain **OPEN**.
6. **Performance:** No meaningful wall-clock throughput benchmark has yet
   been conducted; don't trade correctness for speculative speed claims.

## Recommended next step

Preserve this expanded research in an isolated checkpoint once the user's local
suite reproduces. Then use the pointwise and worst-case evidence to build a
**targeted numerical error-attribution instrument**, testing geometric-to-
geopotential conversion, layer-base values, exponential evaluation, and final
pressure/density separately. Accept neither V2 alternative as production yet.
