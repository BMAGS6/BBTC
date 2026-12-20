# BBTC EB5.2 — A1-N3 ABI + C-library Compatibility Probe V1

> **UNACCEPTED RESEARCH.** Designed against baseline Git commit `2d06563adb5171c48a6a9c008a75fab2aad4a842`. No changes to the sealed EB5.1 code, the accepted A1-N2D D01–D09 model, the existing V3 evaluator, or any production contract.

## Why this test exists

C's `long double` is not a universal binary format. Even a compiler flag that changes `LDBL_MANT_DIG` is **not sufficient** evidence of a runnable new ABI: calls to system `libm` and `libc` functions (`frexpl`, `nextafterl`, `fmal`, `strtold`, `printf("%La")`) must agree with the chosen calling convention and representation. An x86-64 Linux toolchain may accept an alternate `-mlong-double-*` option while linking against a C library built for the host's default `long double` ABI.

The verifier classifies each runnable combination as `DEFAULT_OK`, `ALT_QUALIFIED`, `ALT_UNAVAILABLE` (compiler/linker cannot create the executable), or `ALT_INCOMPATIBLE` (program or independent numerical validation fails). An incompatible alternate profile is **not** evidence that BBTC's mathematical model or source code is wrong, and it is **not** reported as a successful alternate ABI qualification.

## Procedure

`abi_probe.c` first checks native C23 `FLT_RADIX`, significance/exponent information, `FE_TONEAREST`, `frexpl`, `nextafterl`, `fmal`, `strtold` and `%La` output. Python validates hexadecimal output **as exact fractions**, without narrowing `long double` to Python binary64. It then compiles and runs the **unchanged committed** `EB5_2_A1_N3_PORTABILITY_REFERENCE_V1/portable_boundaries.c` with the same flags and independently verifies all 18 exact threshold/predecessor comparisons, all 90 neighbor classifications and all three native FMA witnesses. The exact-reference source is checked against its published SHA-256 before use.

The script tries GCC and Clang at `-O2`, first in the default ABI and then, *only as optional experimental profiles*, with `-mlong-double-64` and `-mlong-double-128`. The alternates are not separate systems or independently installed C libraries. Failure to execute an alternate compatible ABI is reported as incompatible/unavailable, without making the default test pass falsely. Both default compiler tests are required to succeed. Program execution and build output are captured in private temporary storage and never written to the Git tree.

Run in this directory:

```bash
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 verify_abi.py
```

Requires Linux/Unix-like host, Python 3, working `gcc` and `clang` with C23 support and access to the sibling committed reference directory. `-ffast-math` is not used or permitted by the test source. The probe itself is intentionally separate from the full atmosphere evaluator and provides no production ABI guarantee.

## Local author-side qualification (not an expected user result)

The package was built and executed on a Debian 13 x86-64 container with GCC
14.2.0 and Clang 17.0.0. The default ABI passed in both compilers
(`long double`: 64 significand bits, 16 storage bytes). Optional `ld64` and
`ld128` builds were rejected at runtime by the preflight (GCC status 14,
`strtold` mismatch; Clang status 12, `nextafterl` mismatch). These are
**observations of this particular compiler/runtime configuration**, not
assertions that the formats themselves are invalid or inherently unsupported.

GCC documents that overriding a target's default `long double` ABI can change
structure layout and function calling conventions. That warning motivates the
explicit compatibility checks in this experiment:
<https://gcc.gnu.org/onlinedocs/gcc/x86-Options.html>.

## Scope and known limits

- A passing **default** test revalidates the existing, actually running compiler/C-library format.
- An `ALT_QUALIFIED` result is evidence that a *specific flag + libc/libm combination* passed this narrow test. It is **not** equivalent to qualification of Windows, macOS, musl, a different architecture or a different compiler library.
- An `ALT_INCOMPATIBLE` result for `-mlong-double-64` or `-mlong-double-128` likely indicates compiler/runtime ABI incompatibility, but does **not** identify the exact causal defect. Build and preflight details should be investigated before claiming any definite cause.
- This suite verifies specific `frexp`, `nextafter`, `fma`, `strtold` and hex-format witnesses, selected boundaries and neighboring numbers; it does not certify full `exp`, `pow`, pressure, density, acoustics, or all floating-point values.
- These optional `-mlong-double-*` builds must not be used to declare a new supported ABI without a matching runtime, independent end-to-end tests, and an accepted support matrix.
- An unsupported alternate build must **never** be counted as an ABI successfully tested.

**Next gate:** After capturing results on an actual machine, assess whether to provision a genuinely independent binary128 toolchain/runtime and a Windows x64 build. Only accepted ABI profiles can enter A1-N4 whole-atmosphere holdout qualification.
