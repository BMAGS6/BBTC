# A1-N3 portability reference — review notes (not an accepted implementation)

## R1. Design findings

The integer inequality `(R-H)*z >= R*H` can be tested without a floating
intermediate when native `z` is decomposed into binary significand/exponent.
The integer products and shifts fit in 384 bits for `z >= 10'000 m` and
significand precision <= 192 bits. This avoids embedding x87 threshold
constants, avoids relying on `long double` being 80-bit, and avoids relying on
compiler-specific object layouts. All three type families use their own native
frexp/nextafter intrinsics; double precision is never used to hold an extended
input. Unsupported fenv/radix/mantissa configurations reject explicitly.

**Important**: The initial archive proves reproducibility only on its tested
host; true binary128 support is *designed* here, not tested under binary128.
Exotic floating-point implementations also need assessment of standard
library `frexp`, `nextafter`, `printf %La`, `fma`, and locale behavior.

## R2. Speed and implementation tradeoff

Bit-by-bit significand extraction and up to six multiword comparisons are
not a no-cost hot-path operation. This method is a correctness reference
and a possible slow but portable fallback, not a production performance
recommendation. A production implementation could select a validated
native constant table by proven `FLT_RADIX`, significand and exponent
properties, or derive thresholds at initialization using this exact
comparator; verify initialization determinism, memory lifetime, and
thread-safety with no unreviewed mutable global cache.

Before using the exact comparator for per-sample dispatch, benchmark it
against table comparisons and quantify the latency impact on EB5.1 provider
sampling. Do not optimize it without maintaining boundary exactness.

## R3. Floating-point environment

The experiment requires `FE_TONEAREST` when run and disallows `-ffast-math`.
Significand extraction uses exact powers-of-two and subtraction, but the
FMA witness and subsequent evaluator depend on toolchain/libm behavior.
The probe does **not** establish correct rounding of `exp`, `pow`, `sqrt`,
`fma`, or C decimal literal translation over the entire range, nor rule out
ABI calling-convention incompatibilities. It does not test other rounding
modes, 32-bit targets, musl, Windows, binary128 libraries or `long double`
53-bit alias ABIs. These remain qualification tasks.

## R4. Independent reference

C recovers bits via `frexp` into integer limbs; Python instead decodes `%a`
hex digit text as an exact `Fraction`. It does not convert `long double`
through Python's binary64 `float`. Both methods compare against USSA76's
rational geometric thresholds. The Python source independently verifies
that the C-produced predecessor is below, and threshold is at/above, the
ideal mathematical boundary. This is **conditional evidence**, not a formal
proof of every supported platform's `printf` and `frexp` correctness.

## R5. Next acceptance gates

1. Verify the exact threshold implementation on additional native formats,
   including a 53-bit `long double` alias and binary128 where available.
2. Evaluate whether static format-dispatched thresholds suffice for supported
   public builds; compare performance with this exact reference.
3. Verify C floating-point environment (`FE_TONEAREST`, fast-math exclusion)
   and tolerance-specific effects of `libm` across toolchains.
4. Freeze the supported ABI list and finalize a safe, explicit unsupported-
   target failure policy before integrating with V3.
5. With A1-N3 closed, run A1-N4 independent holdout for the already accepted
   D01–D09 scientific model and the selected C23 implementation.

No A1-N4 provisional tolerance is accepted by this package.
