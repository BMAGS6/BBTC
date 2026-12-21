# BBTC EB5.2 — A1-N3 Initial Platform Support and Failure Policy: Accepted Record V1

> **ACCEPTED PROJECT ENGINEERING POLICY P01–P10; NOT PRODUCTION CERTIFICATION.**
> Approval records the owner's explicit statement, **“Other than that, I approve of P01-P10 as written.”**, in the project conversation dated **2026-12-21 (America/New_York)**. The decision approves the previously committed *policy proposal as written*. It does not certify any production platform, numeric error limit, public API, or A1 implementation.

## 1. Reviewed text and historical baseline

- **Approver:** BBTC project owner (explicit conversational approval; no cryptographic signature claimed).
- **Approval date:** 2026-12-21, America/New_York.
- **Disposition:** P01–P10 **ACCEPTED as engineering policy and initial qualification strategy**; scope remains that of the draft.
- **Exact reviewed draft:** `docs/design/candidates/EB5_2_A1_N3_INITIAL_PLATFORM_SUPPORT_POLICY_DRAFT_V1.md`.
- **Draft's publishing commit:** `c73d4abb76d14263398749e59b8c9485261aa1f3`.
- **Verified source-file Git blob SHA-1:** `3244a41d7eccde3288c4daaabfdc357e13c5b15e`.
- **Current evidence checkpoint at disposition:** `e038301da2dd0770a977b836c9207e2ca3a47cfc` (A1-N4 independent holdout pilot, published).
- **Branch:** `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
- **Prior accepted science:** A1-N2D D01–D09 in `EB5_2_A1_N2D_SCIENTIFIC_MODEL_DECISIONS_ACCEPTED_V1.md` remains unchanged.
- **Rule of preservation:** Do not edit the previously published proposal or existing experimental reports to retroactively mark their contents accepted. Preserve the EB5.1 seal and the historical research.

## 2. Accepted policy register — verbatim substantive P01–P10 text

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

## 3. What this acceptance does and does not authorize

### Authorized

1. Conduct **initial A1-N4 whole-atmosphere numerical qualification** on the matching, previously tested Linux GCC/Clang native binary32/binary64/x87-extended profiles.
2. Use the independently verified **exact-integer boundary classifier** as the correctness anchor, and a **transactionally initialized, caller-owned native threshold table** as the preferred candidate fast-path strategy.
3. Reject unsupported ABIs and unsupported rounding environments explicitly, without silently narrowing `long double` or replacing bad inputs with an atmospheric default.
4. Defer genuine binary64-alias `long double`, native binary128 `long double`, Windows, alternate C libraries and other target ABIs to individually documented expansion qualification gates.
5. Reconcile future public statuses, layouts, ownership, and source integration through separate review; preserve accepted scientific D01–D09 semantics.

### Not authorized

- No A1 production implementation, public C23 API/ABI, or automatic acceptance of a new platform.
- No approval of old screening ULP ceilings as global bounds.
- No approval of libm-wide error claims or the 86 km A2 model.
- No edits to EB5.1's sealed contract or historical research reports.
- No mandate to use the **optional** C23 `_Decimal32`, `_Decimal64`, `_Decimal128`, `_Decimal64x`, or `_Decimal128x` types: a separate feasibility study may be undertaken without altering the accepted binary-input semantics.

## 4. Next verification gates

| Gate | Disposition after this record | Required evidence |
|---|---|---|
| A1-N3 policy | **ACCEPTED** | This durable approval record; research evidence remains platform-specific. |
| A1-N3 production portability | **OPEN** | Final chosen ABI/toolchain/fenv feature checks, integration status mapping, and robust failure behavior. |
| A1-N4 pilot | **PUBLISHED, PASSED AS RESEARCH** | Existing 1,728-input/four-output independent pilot; finite holdout does not certify global bounds. |
| A1-N4 comprehensive | **OPEN** | New independent inputs and seeds, dense boundary and interpolation-knot neighbors, per-layer error profiles, source/oracle precision checks, compiler/libm metadata, sanitizer and fenv audit. |
| A1-N5 acceptance | **OPEN** | Review error budgets, supported-platform list, implementation, documentation, and promotion into the cumulative EB5.2 candidate contract. |

## 5. Documentation and maintenance rules

- This record's P01–P10 paragraphs reproduce the approved wording of the committed draft; they are not an amendment or a replacement for the draft's evidence inventory and mandatory qualification gates.
- Store the precise acceptance record as a separate file; do not edit the committed draft or earlier reports.
- Any policy change requires a versioned superseding decision, explicit rationale, impact on tests and ABI support, and renewed project-owner approval.
- C23 production code shall receive Doxygen documentation for SI units, native precision and ABI prerequisites, source constants, mathematical boundary proofs, `FE_TONEAREST` assumptions, output/error determinism, state lifetime, and thread-sharing constraints.

**End of A1-N3 P01–P10 accepted engineering-policy record.**
