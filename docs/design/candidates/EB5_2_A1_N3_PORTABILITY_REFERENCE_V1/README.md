# BBTC EB5.2 — A1-N3 Native Portability Reference V1

> **RESEARCH-ONLY EXPERIMENT; NOT ACCEPTED C23 API, ABI SUPPORT LIST, OR ERROR TOLERANCE.**
> Based on accepted A1-N2D decisions D01–D09, committed as
> `f80e7e96ae9e271a3664699bff8bdeeefbfc4f19` on
> `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
> No V3 scientific arithmetic, production BBTC implementation, EB5.1 seal, or
> authoritative contract is modified.

## Purpose

The V3 `threshold_fma` implementation correctly classifies geometric inputs
on the tested native `float`, `double` and x86-style extended `long double`
formats, but contains **format-specific hexadecimal thresholds**. A library
that silently copies those thresholds onto binary128 or a 53-bit `long double`
alias to `double` would not satisfy accepted D02.

This package demonstrates a **format-independent correctness reference** for
radix-two native floating point, including binary32, binary64, 64-significand-bit
extended precision and (subject to testing on an actual machine) binary128.
It never casts `long double` through `double` or inspects an implementation's
floating-point object representation. It also reports the *actual compiler*
format characteristics, instead of using `sizeof(long double)` as a proxy for
significand bits.

## Exact mathematical decision

Source: U.S. Standard Atmosphere, 1976, geometric/geopotential relation,
nominal Earth radius `R = 6'356'766 m`, Table 4 internal geopotential
boundaries `H_b = { 11, 20, 32, 47, 51, 71 } km`. For a finite geometric
altitude already represented in native binary floating point, test

    z >= R*H_b/(R-H_b).

Since `R > H_b` is positive, the mathematically equivalent comparison is

    (R-H_b)*z >= R*H_b.

`portable_boundaries.c` uses native `frexpf` / `frexp` / `frexpl` to recover
*each input's own exact binary significand and binary exponent*. Binary-digit
recovery uses only exact multiplication by two and subtraction of zero/one.
The code compares bounded **unsigned integer** magnitudes, using 12 32-bit
limbs. In this bounded domain no overflow occurs for binary significands of
up to 192 bits. There is no allocation, external arbitrary-precision library,
`__int128`, or cross-family cast.

The layer beginning at the threshold is selected when equality holds. The
reference considers finite `10'000 <= z <= 86'000 m`; the general classifier
returns layer zero below 10 km, because the first internal layer transition
occurs above 11 km. This is **not** a complete public input-validation API;
that remains with BBTC's domain, NaN, infinity and status contract.

For each of 18 native-type/boundary combinations, the probe starts from a
rough native division and moves with `nextafterf` / `nextafter` / `nextafterl`
until it obtains the **smallest supported native value at or above the exact
rational threshold**. Independent `fractions.Fraction` arithmetic in Python
rechecks both sides and all five values from offset -2 through +2.

## Experimental configurations and source files

- `portable_boundaries.c` — documented C23 exact-rational comparison, native
  format characterization, transition-neighbor reporting and fused-arithmetic
  witness. The threshold-search loop is bounded at 4,096 adjustments; failure
  aborts explicitly.
- `verify_portability.py` — independent binary-hex parser, integer-rational
  comparisons and GCC/Clang runner. It uses no `float.fromhex` conversion of
  the `long double` values (which would demote them in Python).
- `test_portability.py` — separate structural tests; when run inside the
  original BBTC repository it also checks previous A1.3 rational thresholds.
- `abi_profiles.csv`, `thresholds.csv`, `neighbor_cases.csv`, `fma_witness.csv`
  — reproducible **host-specific** snapshots, not cross-ABI expected bytes.
- `REVIEW_NOTES.md` — limits, performance and acceptance work.
- `SHA256SUMS` — source-document checksums. Reports are independently
  regenerated and compared byte-for-byte on the same ABI.

### Run (inside this package directory)

```bash
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 verify_portability.py --verify
PYTHONDONTWRITEBYTECODE=1 python3 test_portability.py
```

Requires Python 3, GCC, Clang, and C23-capable standard libraries; uses `-lm`
under GCC and Clang with `-O0` and `-O2`, `-Wall -Wextra -Werror -pedantic`.
No network, no production writes, no new dependency, and no external file
mutation. Temporary executables are built in an automatically deleted temp
folder. Failures in compilation or output verification are fatal.

If testing a different ABI, don't overwrite old evidence and call it a failure.
Run `--write` **only in a separate copy/new package and document that ABI**.
A byte-different snapshot is expected when its floating-point representation
is legitimately different.

## Evidence scope and results on the development host

The initial environment reported `FLT_RADIX == 2`; significand bits were
24 (`float`), 53 (`double`) and 64 (`long double`, stored in 16 bytes).
Four compiler/optimization profiles each produced:

- 18 native transition thresholds, independently rationally verified.
- 90 exact native neighbor classifications (-2/-1/0/+1/+2).
- Three nontrivial native FMA witnesses. On each type, a fused expression
  `(1+epsilon)*(1-epsilon)-1` equals `-epsilon^2` exactly; results are verified
  as exact rationals and do not require a double-rounded intermediate.

Across all builds: 12 ABI profile rows, 72 threshold rows, 360 near-boundary
rows and 12 FMA rows. These are **research observations, not global
correctness or performance claims**.

## Safety and non-goals

This is a *scientific-atmosphere floating-point classification study*, not a
ballistic solver, projectile path optimizer, or firearm configuration tool.
It does not implement a full atmospheric evaluator or alter the preferred
V3 source. No assumptions about CoH coordinate frames or game input enter it.

## References

- Original USSA76: <https://ntrs.nasa.gov/citations/19770009539>.
- Accepted model decisions: `docs/design/candidates/EB5_2_A1_N2D_SCIENTIFIC_MODEL_DECISIONS_ACCEPTED_V1.md`.
- Prior exact-boundary evidence: `docs/design/candidates/EB5_2_A1_3_BOUNDARY_RULE_V1/`.
- Preferred evaluator candidate: `docs/design/candidates/EB5_2_A1_3_CORRECTED_EVALUATOR_V3/`.

## Sanitizer pass

`PYTHONDONTWRITEBYTECODE=1 python3 run_sanitizers.py` builds the unchanged C23
reference under GCC/Clang ASan and UBSan in temporary directories. It verifies
output inventory and reports no sanitizer diagnostics; it is **not** a proof of
all-platform safety, physical accuracy or floating-point numerical tolerance.
