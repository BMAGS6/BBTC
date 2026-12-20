# BBTC EB5.2 — A1-N3 Initial Platform Support and Failure Policy (Draft V1)

> **CANDIDATE ENGINEERING POLICY — NOT ACCEPTED.** Prepared 2026-12-20. This document records an initial native-ABI qualification scope and explicit failure strategy for the *dry USSA76 A1 lower-atmosphere model*. It does **not** accept a production library API, numerical ULP limits, whole-atmosphere accuracy, or the cumulative EB5.2 contract. It does not change the EB5.1 seal, the accepted scientific decisions D01–D09, or the experimental V3 source.
>
> **Evidence baseline:** commit `92fe8e2c8f17d65129d37ec4354bab1f095df2e4` on `rewrite/eb5_2_standalone_atmosphere_contract_v1`. This document is a forward-looking policy proposal, not a claim that new software has been installed or accepted.

## 1. Scope and non-negotiable distinctions

1. **Scientific semantics are accepted:** `EB5_2_A1_N2D_SCIENTIFIC_MODEL_DECISIONS_ACCEPTED_V1.md` approves D01–D09. Direct A1 takes native geometric altitude in metres on the closed interval `0 <= z <= 86'000`. The exact represented native input determines layer membership; no rounded `H(z)` is allowed to change the decision.
2. **Boundary research is verified on observed configurations:** exact-rational thresholds, immediate neighbors, native fused witnesses, per-instance lifecycle and fast-path measurements passed their respective sampled tests. These do not establish complete thermodynamic accuracy or a global ULP guarantee.
3. **A native C type is not a universal ABI:** `LDBL_MANT_DIG` and `sizeof(long double)` describe a format, but cannot certify the compiler, `libc`, `libm`, calling convention, formatting and runtime agree. A compiler flag alone does not qualify a new ABI.
4. **An auxiliary extension is not native `long double`:** GCC `__float128` with libquadmath passed 113-bit boundary testing, but must not be listed as certified ISO C23 `long double` binary128 support.
5. **Support claims are per tested environment and feature:** boundary correctness, standard-library compatibility, full-state numerical accuracy and public API/ABI stability are distinct acceptance gates.

## 2. Evidence inventory and current observed configurations

| C family / configuration | Observed evidence | Current disposition |
|---|---|---|
| Native `float`, radix 2, 24 significand bits, 4-byte storage | GCC/Clang `-O0` and `-O2`; exact threshold and neighbor tests; lifecycle and sanitizer research | **Eligible for initial A1-N4 qualification** on matching tested targets; **not yet production accepted** |
| Native `double`, radix 2, 53 significand bits, 8-byte storage | Same families of tests as above | **Eligible for initial A1-N4 qualification**; **not yet production accepted** |
| Native `long double`, radix 2, 64 significand bits, 16-byte storage, x86 extended precision | Default GCC/Clang ABI preflight plus exact classifier/lifecycle tests | **Eligible for initial A1-N4 qualification** only with matching compiler/runtime ABI; **not yet production accepted** |
| GCC auxiliary `__float128` with libquadmath, 113 significand bits, 16 bytes | GCC `-O0`/`-O2`, ASan/UBSan: six cutoffs, 30 neighbors, 1,024 independent rational cases, FMA witness | **Auxiliary research evidence**, *not* ISO native `long double` support or A1-N4 four-output qualification |
| `-mlong-double-64` on current x86-64 host runtime | GCC preflight code 14 (`strtold`); Clang code 12 (`nextafterl`) | **Incompatible experiment; not qualified**. Does not establish an inherent defect in 53-bit `long double` |
| `-mlong-double-128` on current x86-64 host runtime | GCC preflight code 14 (`strtold`); Clang code 12 (`nextafterl`) | **Incompatible experiment; not qualified**. Does not establish an inherent defect in native binary128 |
| Real 53-bit-alias or 113-bit native C `long double` toolchains with matching `libc`/`libm` | Not yet executed as such | **Not qualified; expansion gate** |
| Windows, alternate CPU architectures, 32-bit, musl and other runtime environments | No matching complete native-target qualification recorded | **Not qualified; expansion gate** |

**Evidence warning:** GCC and Clang passing on the same x86-64 host is compiler diversity, not multiple independent platform/ABI samples. All baseline assertions must be rechecked when the compiler, C library, operating system, architecture, flags or native type model changes.

### Committed evidence paths

- `docs/design/candidates/EB5_2_A1_N3_PORTABILITY_REFERENCE_V1/` — exact binary significand comparison and independent rational verifier.
- `docs/design/candidates/EB5_2_A1_N3_FASTPATH_BENCHMARK_V1/` — native threshold fast path versus reference; host-specific timing.
- `docs/design/candidates/EB5_2_A1_N3_THRESHOLD_LIFECYCLE_V1/` — transactional, caller-owned table initialization, failure injection, threads and fenv rejection.
- `docs/design/candidates/EB5_2_A1_N3_ABI_COMPATIBILITY_PROBE_V1/` — default-vs-forced `long double` C-library self-tests.
- `docs/design/candidates/EB5_2_A1_N3_BINARY128_AUXILIARY_V1/` — GNU `__float128`+libquadmath exact 113-bit tests.
- `docs/design/candidates/EB5_2_A1_NUMERICAL_ACCEPTANCE_DRAFT_V1.md` — previous V3 screening envelopes, **not accepted limits**.

## 3. Proposed initial support policy — review requested

**P01 — Initial target scope.** Prioritize native binary-radix `float` (p=24), `double` (p=53) and x86 extended `long double` (p=64) **on tested GCC/Clang Linux environments with compatible runtime libraries** for A1-N4 whole-evaluator qualification. This is a finite initial target, not a universal statement that these macro combinations always work.

**P02 — Explicit environment qualification.** A passing format check alone is insufficient. Target profiles require documented compiler/version, architecture, OS and C runtime, exact build flags, `libm` behavior, supported rounding mode and reproducible independent threshold verification. No `sizeof(long double)`-only dispatch, no unverified assumption that a compiler ABI override is safe.

**P03 — Correctness anchor.** For each native family and each of the six geopotential boundaries, the exact mathematical comparison is `(R0-Hb)*z >= R0*Hb`, with `R0=6'356'766 m` and `Hb` at 11/20/32/47/51/71 km. The cutoff is the *least representable native value* satisfying this relation. Verify the cutoff and its immediate predecessor by the independent exact-integer reference; prove ordered cutoffs for each accepted ABI.

**P04 — Runtime selection.** Prefer six **validated native thresholds** used as ordinary comparisons for the sampling hot path; perform any exact-integer work during qualification/initialization, not during every request. Fast classification is conditional on successful initialization and a valid request. Do not replace exact-input decisions with rounded geopotential intermediates.

**P05 — Instance lifecycle and failure semantics.** Prefer a caller-owned, immutable-after-initialization, per-family threshold table. Initialization first sets the output to a known empty state, constructs/verifies all six cutoffs in local storage, and publishes a ready table only on complete success. Failure must never expose a partially initialized usable table. Avoid hidden process-global mutable caches, unexplained allocation and implicit cross-family precision demotion. Exact public statuses and record layouts are **not yet selected**.

**P06 — Floating-point profile.** For the initial candidate, require `FE_TONEAREST` at initialization and evaluation, exclude `-ffast-math` and unqualified excess-precision/unsafe-math modes. Audit the chosen compiler's floating environment/optimizer contract (including C `FENV_ACCESS` support where relevant). A runtime `fegetround()` check is not by itself proof that a build respects dynamic rounding changes. Unsupported modes fail explicitly rather than produce apparently normal values.

**P07 — Unsupported/invalid inputs.** Do not silently fall back to `double`, silently clamp out-of-domain altitudes, or substitute a default atmosphere. NaN, infinities, negative geometric altitudes and altitudes greater than exactly `86'000 m` must be distinguished from legitimate valid zero inputs under existing BBTC status precedence; preserve deterministic failure output. Exact public error-code mapping requires a separate integration review.

**P08 — Alternative formats.** A native binary64-alias `long double` or native binary128 `long double` may be added *only* after matching compiler + C-library ABI tests, native threshold-neighbor qualification and independent A1-N4 whole-evaluator accuracy tests. Auxiliary GNU `__float128` remains an opt-in research track until explicitly designed as a public extension.

**P09 — Concurrency and ownership.** Tables may be shared read-only *after* successful publication, with lifetime owned by the caller. Do not write or reinitialize a table concurrently with readers. Existing pthread test observations do not constitute a C memory-model proof for simultaneous modification; production data-race handling and public lifetimes must be documented.

**P10 — Precision and domain claim.** The selected A1-N2D model is dry USSA76 reference atmosphere only, and its reported upper-altitude formal acoustics does not establish continuum physical validity. Neither the historical 86 km A1/A2 ppm differences nor the previous V3 sample maxima may be presented as C implementation error tolerances.

## 4. Required gates before describing anything as production supported

1. **Reconcile contract/API integration:** inspect sealed BBTC statuses and accepted EB5.1 environment/sample structures; specify exact new A1 public/private APIs, error precedence, zeroed failure outputs, ownership and C++ inclusion without changing sealed interfaces inadvertently.
2. **Qualify compiler/fenv:** verify compile flags, native type model and math-function contracts in actual candidate builds. Explicitly fail unknown or unsupported configurations; do not infer support solely from `FLT_RADIX`, precision or storage bytes.
3. **Verify full evaluator:** subject the selected C23 implementation to **A1-N4 independent holdout** using exact represented-native inputs and a freshly generated high-precision oracle following accepted D01–D09. Verify kinetic temperature, pressure, density and formal sound speed; include domain/status failures, 13 Table 8 knots and near-neighbors, six layer transitions, 80/86 km and neighboring represented values.
4. **Adjudicate errors:** measure ULP, absolute and relative errors separately for all outputs, with build/ABI-specific results, and assess boundary continuity and model-source precision separately. Do not convert screening targets into guaranteed global bounds without analytic justification and review.
5. **Review production readiness:** only after the above, make the A1-N5 acceptance decision and promote supported statements to the cumulative EB5.2 design candidate. Preserve EB5.1's sealed implementation and historical research evidence.

## 5. Immediate recommended sequence

- **A1-N3 policy review:** Check P01–P10, especially narrowing the first supported *targets* to those tested rather than promising every platform with p=24/53/64. No new ABI experiments are required to begin A1-N4 on the existing target.
- **A1-N4 preparation:** Freeze the ideal mathematical oracle using accepted D01–D09; identify an independent seed/input generation strategy not reused from V3 development. Record compiler/libc/fenv metadata per run.
- **A1-N4 execution:** Run full four-output holdouts on the qualified host with GCC/Clang, `-O0`/`-O2`, and sanitizers, while also separately checking the six exact-boundary classification rules and the table knot neighborhoods.
- **Expansion later:** Pursue native alias/binary128, Windows and alternate C-library ABIs as separate qualified targets, not as excuses to block initial scientific acceptance indefinitely.

## 6. Review status and ownership

- **P01–P10:** **PROPOSED; NOT APPROVED.** This policy is a review candidate and has not been incorporated into an authoritative BBTC contract.
- **Current technical evidence:** approved model D01–D09; published N3 reference, fast-path benchmark, lifecycle, native-ABI and auxiliary-113-bit experiments.
- **Production A1 numerical tolerances:** **UNACCEPTED**; original V3 screening targets are unchanged.
- **Next decision:** approve/amend this *initial target and failure policy*, explicitly separate from D01–D09 scientific-model approval.
- **Recordkeeping:** preserve this draft at a specific commit and create a separate accepted disposition if reviewed; do not retroactively rewrite prior research to pretend new platforms were tested.
