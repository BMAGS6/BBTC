# BBTC EB5.2 — A1-N3 fast-path versus exact-reference benchmark V1

> **RESEARCH ONLY — NOT AN ACCEPTED PRODUCTION IMPLEMENTATION, ABI LIST, OR NUMERICAL TOLERANCE.**
>
> Expected branch ancestor: `2bf771bac3768425de0cea41da89da424824d05d`.
> This package is installed as a **sibling directory** of the published
> `EB5_2_A1_N3_PORTABILITY_REFERENCE_V1/` research package.

## Purpose

Compare a six-entry, native-precision **preverified threshold table** against
our previously published exact significand/integer classifier for the six
USSA76 geopotential layer transitions. The purpose is to quantify whether
per-request exact multiword integer comparisons belong on BBTC's hot path, not
to change the accepted A1-N2D scientific model.

For each native family (`float`, `double`, `long double`) and each geopotential
height `H_b`, the mathematically exact classification is:

`(R-H_b)*z >= R*H_b` with `R = 6'356'766 m` and
`H_b = {11'000,20'000,32'000,47'000,51'000,71'000} m`.

**A layer beginning at the boundary owns the exact boundary.** The input `z`
is the exact represented native binary value; no conversion from `long double`
to `double` is permitted.

## Method

- `fastpath_benchmark.c` includes the **unchanged** published
  `../EB5_2_A1_N3_PORTABILITY_REFERENCE_V1/portable_boundaries.c` as a test
  translation unit with only `main` temporarily macro-renamed. This deliberate
  inclusion is confined to the research harness; it is **not a production
  integration pattern**.
- For each native type, six fast-path thresholds are generated **once** from
  a rounded native estimate, then adjusted using the exact integer comparison
  and `nextafter` to the *smallest representable native altitude* at or above
  the exact rational transition. This happens at test initialization; the
  classifier itself uses only the six comparisons.
- Every computed cutoff and its predecessor are checked with the exact C
  reference and independently with Python `Fraction` applied to `%a`/`%La`
  output. On the previously qualified host ABI they must also match the
  earlier committed `thresholds.csv` snapshots.
- For each family, verify that **2,048** deterministic native inputs have the
  same layer under the fast and reference methods; the set includes -2/-1/0/+1
  values around all six cutoffs, 80 km neighbors, and the 86 km endpoint.
- Clock measurements use POSIX `CLOCK_MONOTONIC`, five trials, alternating
  measurement order, with independent repeat counts to obtain usable timer
  resolution. Report the **median** observed ns/classification and one-time
  native cutoff initialization cost. Reported ratios compare methods over the
  *same set of inputs*, not output thermodynamic computations. Inputs are read
  through a volatile-qualified pointer during timing to prevent the compiler
  from hoisting repeated classifications out of the measured loop. The load
  overhead is not subtracted, so the measured numbers are approximate.
- GCC/Clang `-O0` and `-O2`, strict C23, `-Wall -Wextra -Werror -pedantic`.
  Compilation with `-ffast-math` is required to fail explicitly.
- No global mutable cache in production: the research threshold arrays are
  local stack values. Any production caching, constant tables or startup
  process must receive separate API/lifecycle/thread-safety review.

## Requirements and command

Requires Linux/POSIX `CLOCK_MONOTONIC`, GCC and Clang with C23 support,
Python 3, libc/libm with `frexp`, `nextafter`, `fma`, and the adjacent
committed portability reference package. The probe requires binary radix,
`FE_TONEAREST`, and a significand no wider than 192 bits, matching its
published reference. **This experiment is not a Windows portability test.**

From inside this directory:

```bash
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 run_benchmark.py
```

The Python script creates executable files **only in an automatically cleaned
OS temporary directory**. It prints host-specific observations to the
terminal. It does not rewrite the published `abi_profiles.csv`,
`thresholds.csv`, `neighbor_cases.csv`, or `fma_witness.csv`, and does not
stage, commit, push, or modify BBTC code.

If you want to retain a local measurement, redirect stdout to a file
**outside** the repository, e.g. `/tmp/bbtc_a1_n3_fastbench_run.txt`.
This research package intentionally contains **no committed benchmark CSV**:
run times vary with machine frequency, cooling, scheduling, CPU power states,
compiler version and OS activity. Raw performance observations must be
associated with a recorded hardware/toolchain profile before supporting an
implementation decision.

## Interpretation and limitations

- A matching classification result proves agreement on the **sampled inputs**.
  The exact integer classifier still serves as the definition-level
  reference. Finite testing is not a proof over every native input.
- The chosen fast thresholds are verified at their immediate neighbors;
  their **correct selection for every finite native input in the supported
  domain** follows from monotonic ordering of representable numbers and the
  exact comparison criterion, *conditional on* proper native IEEE-like
  ordering and correctly implemented `nextafter` and exact comparator.
- The benchmark does not measure A1 pressure/density `libm`, SIMD vectorization,
  surrounding EB5.1 provider overhead, thread contention, or end-to-end
  ballistic simulation cost.
- A type's format must be proven using native properties; `sizeof(long double)`
  alone is insufficient. Binary128 and `long double` aliases remain untested
  unless actually executed on another supporting platform.
- Numeric screening ULP targets and historical source audit results remain
  unchanged. No V3 evaluator or authoritative design contract is edited.

## Required next gate

Use the per-family results to choose the appropriate **portable threshold
construction policy**, with explicit failure behavior on unverified ABIs.
Then test the policy on additional native formats and toolchains; only after
A1-N3 is qualified should A1-N4 independently hold out thermodynamic accuracy
and A1-N5 consider numerical tolerances for acceptance.
