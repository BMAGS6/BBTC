# BBTC EB5.2 — A1-N3 Auxiliary Binary128 Exact-Boundary Qualification V1

> **RESEARCH ONLY — NOT AN ACCEPTED PUBLIC API, NATIVE `long double` BINARY128 ABI, OR NUMERICAL ACCURACY TOLERANCE.**
>
> Baseline: `c0fd724d58913d26778e8540bead6ebd74f5e008` on branch
> `rewrite/eb5_2_standalone_atmosphere_contract_v1`. This package preserves the
> sealed EB5.1 code, accepted A1-N2D decisions D01–D09, experimental V3
> evaluator, and all previously published A1-N3 source files unchanged.

## 1. Why this experiment is necessary

The previously verified platform uses native IEEE binary32 `float`, binary64
`double`, and x87 64-significand-bit extended `long double`, stored in 16 bytes.
Forcing `-mlong-double-64` or `-mlong-double-128` on the same Linux C library
failed the `nextafterl` or `strtold` ABI preflight. Those profiles are **not**
independent, qualified C libraries. The failures do not invalidate the
exact-rational classification algorithm.

This package tests *genuine 113-bit binary128 arithmetic* as **GCC's non-ISO
`__float128` extension with libquadmath**, without replacing the system's
`long double` type or calling `frexpl`, `fmal`, `nextafterl`, or `printf("%La")`
with an incompatible representation. Its relevant library functions are
`frexpq`, `nextafterq`, `fmaq`, `strtoflt128`, and `quadmath_snprintf("%Qa")`.

**Crucial restriction:** A successful result verifies 113-bit *auxiliary*
arithmetic and the mathematical classification method. It does NOT qualify
113-bit binary128 when represented as native C `long double`, its calling
convention, its math library or production BBTC behavior. `_Float128` and
`__float128` availability is implementation-dependent, and this package
explicitly uses the GNU spelling.

GCC library reference:
<https://gcc.gnu.org/onlinedocs/libquadmath/>
GCC x86 ABI warning:
<https://gcc.gnu.org/onlinedocs/gcc/x86-Options.html>

## 2. Scientific mathematical criterion

For an exact *already-represented native binary128* geometric altitude `z`,
with the selected USSA76 lower model constant `R = 6'356'766 m`, the upper/new
geopotential layer beginning at `H_b` owns `z` iff

    (R - H_b) * z >= R * H_b

where `H_b` belongs to `{ 11'000, 20'000, 32'000, 47'000, 51'000, 71'000 } m`.
The comparison is exact in integer arithmetic after decomposing `__float128`
using its own `frexpq`; native binary128 values are not cast to `double` or
`long double`. The 384-bit unsigned integer helpers are reused from the
published `EB5_2_A1_N3_PORTABILITY_REFERENCE_V1/portable_boundaries.c`, whose
SHA-256 is checked by the runner.

The experiment finds the **smallest representable binary128 altitude at or
above** each exact rational threshold using `nextafterq`. Python separately
parses exact `%Qa` hexadecimal output into `fractions.Fraction`; it does not
coerce a binary128 value to Python `float`.

## 3. What is validated

For each GCC configuration:

- The actual GNU auxiliary type reports 113 bits and 16 bytes, under
  `FLT_RADIX == 2` and `FE_TONEAREST`.
- All six native threshold/predecessor pairs straddle the exact rational
  boundaries; all 30 neighboring inputs (-2 through +2) are independently
  classified by Python rational arithmetic.
- 1,024 deterministic in-domain binary128 inputs agree with Python's exact
  rational layer classification. Each native value is exported as `%Qa`.
- The per-sample fast preverified-threshold classifier agrees with the
  exact multiword classifier on the sampled cases.
- `fmaq((1+epsilon),(1-epsilon),-1) = -epsilon^2` for binary128, where
  `epsilon = 2^-112`; the result is validated as an exact rational.
- `strtoflt128` parses 1.5 correctly; the emitted hexadecimal report is
  checked independently.
- GCC C23 `-O0`, `-O2`, ASan, and UBSan builds produce **identical numerical
  outputs**; `-ffast-math` is rejected.

The complete C program remains a test harness, not a standalone model API.
It includes the immutable original C translation unit by renaming `main` for
research-only access to its static exact-integer helpers. Do **not** copy that
include pattern into production modules.

## 4. Files and commands

- `aux_binary128.c` — native GCC binary128 exact-reference/cutoff/sampling
  experiment; emits hex-native witnesses, not a performance benchmark.
- `verify_binary128.py` — compiles and runs, validates independent exact
  rationals and reports a passing or failing configuration.
- `README.md` — methodology, provenance, qualifications, nonclaims.
- `SHA256SUMS` — source/document fingerprint; no cryptographic signature.

Run from this directory after installing the sibling reference package:

```bash
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 verify_binary128.py
```

Requirements: Linux/Unix-like GCC with C23 support, `quadmath.h`, linkable
`libquadmath`, system math library, Python 3, and the published sibling exact
reference source. It uses standard GCC `-std=c23` plus the GNU `__float128`
extension. This is not an ISO C23-only implementation. All binaries are
built and executed inside an automatically removed Python temporary
folder; no network, repo writes, Git changes, or production edits occur.

A compile or runtime failure should be investigated; **do not silently mark
binary128 qualified**. An unavailable toolchain is not evidence that the
algorithm cannot support that format. Do not install or change a system
compiler solely to make this research package pass.

## 5. Source integrity and acceptance boundaries

The exact reference file's expected SHA-256 is:

    efb9d840501c88dbf912041f74d3ab5197985fecd08e63f1716740b00580fc78

Current platform evidence before this package:

| C type / platform | Representation | Evidence disposition |
|---|---|---|
| C `float` | 24-bit significand | Exact threshold tests passed on observed host |
| C `double` | 53-bit significand | Exact threshold tests passed on observed host |
| C `long double` | 64-bit significand, 16-byte storage | Exact thresholds + ABI preflight passed on observed host |
| GNU auxiliary `__float128` | 113-bit significand | **Subject of this package**, NOT a C `long double` ABI |
| C `long double` aliasing binary64 | 53-bit significand | **Unqualified native ABI** |
| C `long double` binary128 | 113-bit significand | **Unqualified native ABI** |

Correct classification on these sampled inputs is not full atmospheric
pressure, density, kinetic-temperature or acoustic-speed accuracy. No A1-N4
ULP tolerance is accepted. Target ABI format, `libm`, compiler flags, runtime
fenv and storage/interface compatibility must all be reviewed before
accepting a public native precision family.

## 6. Recommended next step

1. Run this experiment on a compatible GCC/libquadmath environment. Preserve
   a full copy of the output with compiler and host version if it passes.
2. Prepare A1-N3 support-matrix candidate with **only actually tested native
   C type ABIs**; record auxiliary binary128 separately.
3. Qualify an independent native `long double` binary128/alias toolchain only
   when its compiler and libc/libm are built for the same ABI.
4. Once the initial public-target support policy is accepted, proceed to
   A1-N4 independent holdout tests for the complete accepted D01–D09 A1 model.

Evidence is intentionally preserved without touching or weakening accepted
scientific-model decisions or sealed earlier code.
