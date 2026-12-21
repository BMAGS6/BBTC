# BBTC EB5.2 — A1-N4 Qualification Evidence Closure: Review Draft V1

> **REVIEW DRAFT — EVIDENCE INVENTORY, NOT AN APPROVAL.** This record does not
> accept numerical tolerances, qualify a production ABI, certify global error
> bounds, integrate an atmosphere API, approve A2, or alter the sealed EB5.1
> implementation. It does not supersede accepted A1-N2D D01–D09 or A1-N3
> P01–P10. All measurements below are finite observations on stated profiles.

## 1. Scope, baseline and disposition

- **As-of date:** 2026-12-21 (America/New_York).
- **Repository:** `BMAGS6/BBTC`.
- **Research branch:** `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
- **Latest examined checkpoint:** `28b0ef4ef2d3bbf3881ef3c55456963d6fbe7c9a`.
- **Candidate:** unchanged research-only V3 `threshold_fma` evaluator, not
  production BBTC C23 source.
- **Direct A1 domain:** finite represented-native geometric altitude
  `0 <= z <= 86,000 m`. The *future combined dispatcher* will assign exactly
  86 km to A2, per accepted D06; direct A1 nevertheless accepts this endpoint.
- **Outputs:** kinetic temperature, absolute pressure, dry mass density,
  and source-defined *formal* sound speed. This is a dry standard atmosphere,
  not observed weather or proof of high-altitude continuum acoustics.
- **Review conclusion:** A1-N4 sampled scientific-numerical evidence and the
  bounded V3 attribution study are **ready for A1-N5 review**. A1-N4 evidence
  collection may stop under the rule in Section 7. **This is not acceptance**
  of an error bound or completion of P06/production integration.

This inventory was assembled from committed research sources and project-owner
reported execution on Arch Linux. The author-side Debian runs are separately
reported in their original immutable research packages.

## 2. Research evidence and immutable provenance

| Evidence | Commit / location | Establishes | Limitation |
|---|---|---|---|
| Accepted science | `EB5_2_A1_N2D_SCIENTIFIC_MODEL_DECISIONS_ACCEPTED_V1.md` | D01–D09 mathematical conventions, layer membership, geometric interpolation and 86 km ownership | Not an accepted C evaluator |
| Accepted platform policy | `EB5_2_A1_N3_INITIAL_PLATFORM_SUPPORT_POLICY_ACCEPTED_V1.md` | P01–P10 initial Linux/ABI, threshold lifecycle and fenv policies | Not a production support certificate |
| V3 experimental evaluator | `EB5_2_A1_3_CORRECTED_EVALUATOR_V3/` | Source-fingerprinted native-family implementation, stress/continuity and sanitizer utilities | Research-only and ABI-restricted |
| Independent full-output pilot | `e038301` / `EB5_2_A1_N4_INDEPENDENT_HOLDOUT_PILOT_V1/` | Independent 110-digit scientific oracle and 1,728 exact-native pilot inputs | Same oracle reused by later studies |
| Dense second-seed holdout | `b5648db` / `EB5_2_A1_N4_DENSE_ERROR_DISTRIBUTION_V1/` | 5,994 inputs, four builds, 95,904 comparisons; per-layer distributions | Finite samples; screening numbers unapproved |
| Reference convergence | `4999f13` / `EB5_2_A1_N4_ORACLE_CONVERGENCE_V1/` | 89 inputs checked at 80/110/160/220 decimal digits | Same mathematical model; no certified interval bound |
| Targeted V3 stage attribution | `28b0ef4` / `EB5_2_A1_N4_V3_TARGETED_ATTRIBUTION_V1/` | Nine numerical stages; unmodified/traced output equality on 89 inputs × four builds; exact layer selection | Descriptive, not causal decomposition |
| N3 ABI compatibility | `EB5_2_A1_N3_ABI_COMPATIBILITY_PROBE_V1/` | Default libc/native `long double` preflight and exact cutoffs | Alternate ABI flags do not provision matching libc/libm |
| N3 threshold lifecycle | `EB5_2_A1_N3_THRESHOLD_LIFECYCLE_V1/` | Fault-injected atomic table publication, exact cutoffs, read-only reuse and rounding-mode rejection | Research-only lifecycle; not public ABI |

No prior research file or accepted policy is edited by this draft.

## 3. Recorded current-machine execution profile

The project owner reported running the source-fingerprinted research on
**Arch Linux x86-64**, Python **3.14.10**, **GCC 16.2.1**, **Clang 23.1.7**,
and **glibc 2.44**. Tested three native binary formats:

| C family | Effective significand | Storage | Current default test status |
|---|---:|---:|---|
| `float` | 24 bits | 4 bytes | Passed sampled checks |
| `double` | 53 bits | 8 bytes | Passed sampled checks |
| `long double` | 64 bits (x87-style) | 16 bytes | Passed sampled checks |

The C numerical research used `-std=c23`, `-O0`/`-O2`, `-fno-fast-math`,
and `-ffp-contract=off`, plus its documented warning/error flags. Sanitizer
runners used their own documented instrumentation flags. No claim extends to
other compiler versions, C runtimes, ABIs or optimization policies.

The following locally archived outputs were reported as SHA-256 verified;
**their digest values are not incorporated into this versioned document** and
these local logs have not been independently fetched from the user's host:

- `$HOME/BBTC_Research/A1_N4_b5648db/dense_holdout_arch_linux.log`
- `$HOME/BBTC_Research/A1_N4_b5648db/oracle_convergence_v1.log`
- `$HOME/BBTC_Research/A1_N4_b5648db/v3_targeted_attribution_v1.log`
- `$HOME/BBTC_Research/A1_N4_28b0ef4_qualification/n3_abi.log`
- `$HOME/BBTC_Research/A1_N4_28b0ef4_qualification/n3_lifecycle.log`
- `$HOME/BBTC_Research/A1_N4_28b0ef4_qualification/v3_sanitizers.log`

## 4. Numerical results: empirical observations only

The dense holdout used **5,994 unique exact-native cases**, evaluated under
GCC/Clang × `-O0`/`-O2`: **23,976 evaluator requests** and **95,904 numerical
output comparisons**. It reported zero exceedances of the *provisional*
screening envelopes, with 48 overall and 84 per-layer summary records.

**Largest observed dense-sample output errors (ULP):**

| Native family | Kinetic T | Pressure | Density | Formal sound |
|---|---:|---:|---:|---:|
| `float` | 2.238477 | 7.075945 | 8.301059 | 1.132113 |
| `double` | 1.792186 | 9.537125 | 6.879325 | 1.549516 |
| `long double` | 1.580488 | 7.384964 | 8.109210 | 1.081274 |

**Existing unapproved screening ceilings (ULP), not guarantees:**

| Native family | Kinetic T | Pressure | Density | Formal sound |
|---|---:|---:|---:|---:|
| `float` | 4 | 16 | 16 | 4 |
| `double` | 4 | 16 | 8 | 4 |
| `long double` | 4 | 16 | 16 | 4 |

The separate convergence exercise reproduced 89 exact-native cases. Its
maximum observed relative discrepancy between 110- and 220-digit reference
computations was `2.225437746E-108`; the published 110-digit oracle matched
that sample-level result. This supports **precision sufficiency at the
selected inputs**, but not oracle-model independence or certified bounds.

The targeted V3 stage study passed GCC/Clang × `-O0`/`-O2` with **356 traced
evaluations**, **44 witness records**, and **108 per-build stage summaries**.
Its temporary tracing left original outputs byte-identical; all 89 cases per
build used the exact rational atmospheric layer. Largest observed final-stage
values included double pressure `9.537125180` ULP, float density `8.301059014`
ULP and long-double density `8.109210330` ULP. At the double-pressure witness,
base pressure differed from the ideal value by about `0.2061432` ULP while
final pressure differed by `9.537125` ULP: later operations contribute to
the discrepancy. The instrumentation **does not apportion causality** among
`fma`, `log1p`, `exp`, arithmetic or native library routines.

These results do not establish correctly rounded outputs, global worst-case
bounds, certified cross-ABI `libm` behavior, real-weather fidelity, or
unconditional physical acoustic validity at 86 km.

## 5. Current-machine ABI, lifecycle and sanitizer evidence

Three historical suites were rerun on the current machine; all three exited
with status `0` and their outside-repository logs passed SHA-256 verification.

| Suite | Observed results | Interpretation |
|---|---|---|
| N3 ABI preflight | GCC and Clang default `DEFAULT_OK`: binary radix 2, 64-bit `long double` significand in 16 bytes; 18 exact thresholds, 90 neighbors, three FMA witnesses per default build | Evidence for *these default compiler/runtime combinations*, not universal ABI certification |
| Optional ABI overrides | GCC `ld64`/`ld128`: `ALT_INCOMPATIBLE` preflight exit 14; Clang `ld64`/`ld128`: `ALT_INCOMPATIBLE` preflight exit 12; `qualified=2, incompatible=4, unavailable=0` | Neither altered `long double` profile is qualified; incompatibility is not a failure of the normal x87 profile |
| N3 lifecycle | Four normal GCC/Clang -O0/-O2 builds and four ASan/UBSan builds passed; six fault injections per family, 2,048 samples per family, four concurrent read-only threads per family, non-nearest rejection | Strong experimental lifecycle evidence; public C memory-model and initialization/API promises still need review |
| V3 sanitizers | Eight `threshold_only`/`threshold_fma` × GCC/Clang × ASan/UBSan combinations passed; 9,300 statuses each, 9,282 successful and 18 exact-zero failures per configuration | 74,400 evaluated requests without reported sanitizer diagnostics; not an exhaustive memory/UB or numerical proof |

The self-tests and status checks include representative exceptional and domain
cases. Final API status precedence, all possible invalid input combinations,
signed-zero policy and deterministic outputs require an explicit production
integration review; do not infer those public semantics from test-local enums.

## 6. Requirement-to-evidence closure register

Use the following classifications: **EVIDENCED** = supported for the stated
finite research environment; **PARTIAL** = substantial evidence but an explicit
additional decision or audit remains; **DEFERRED** = outside initial A1 scope.

| Requirement | Classification | Rationale / outstanding action |
|---|---|---|
| D01–D04, D06–D09 direct A1 science | EVIDENCED as accepted model | Accepted D01–D09 record and independently formulated nominal oracle; model approval is separate from implementation |
| Exact native layer classification (P03–P04) | EVIDENCED for observed formats | Exact rational cutoffs/neighbor tests and V3 targeted layer selection passed; full production table/initializer review remains |
| Four-output sampled numerical accuracy | EVIDENCED for observed profiles | Pilot + dense holdout; zero provisional screening exceedances; no global bound claimed |
| Independent reference precision sufficiency | EVIDENCED for 89 selected inputs | 110/220-digit convergence; neither interval proof nor independent physical model |
| Error-source attribution | EVIDENCED as diagnostic | Nine stages instrumented without changing output; no algorithm defect demonstrated; no causal decomposition claimed |
| Default platform ABI and C library (P01–P02) | PARTIAL | Current Arch default x87 profile passed; support matrix and toolchain runtime qualifications require A1-N5 decision |
| Alternative `long double` ABIs (P08) | DEFERRED | `ld64` and `ld128` flag-only profiles incompatible; do not advertise support |
| Threshold lifecycle and read-only sharing (P05, P09) | PARTIAL | Research tests pass; copy/publication, concurrent modification rules and public types remain to specify |
| Floating-point environment / optimizer (P06) | **OPEN** | FE_TONEAREST rejection checks passed, but compiler `FENV_ACCESS`, math-optimizer assumptions, excess precision and actual production build contract are not comprehensively qualified |
| Exceptional inputs/failure statuses (P07) | PARTIAL | Research self-tests, nearest-neighbor domain checks and zero outputs passed; reconcile BBTC public statuses, precedence, signed zero and all precision families |
| ASan/UBSan | EVIDENCED within tested harnesses | Eight V3 and four N3 lifecycle sanitizer builds passed on current machine; not exhaustive safety certification |
| A1/A2 combined dispatch and upper atmosphere | DEFERRED | D05–D07 define future seam science; A2 not implemented or approved |
| Public C23 A1 API / production integration | **OPEN** | V3 is research-only; statuses, structures, initialization, concurrency, tests and contract promotion require review |
| Accepted per-family error budgets | **OPEN** | Existing integer ULP ceilings are screening targets; choose testable supported-profile criteria explicitly at A1-N5, without turning finite maxima into global bounds |

**Important:** "EVIDENCED" means evidence exists for a bounded research claim;
it does not itself grant normative acceptance or authorize production usage.

## 7. Decision, stop rule, and A1-N5 handoff

**Recommended A1-N4 research disposition:** *finite numerical research
sufficient to proceed to A1-N5 decision review*, with P06, public API and
formal numerical-error guarantee limitations recorded. No further V3 algorithm
variants, expanded random catalogs or extreme-precision oracles are justified
by the present data.

Reopen numerical-algorithm research **only** on a demonstrated wrong layer,
incorrect status/output, source-model mismatch, output corruption, reproducible
platform regression, or unmet explicit accuracy requirement. No further
experiment should be launched merely to reduce a visually unappealing ULP
maximum.

**A1-N5 review agenda (not decisions already made):**

1. Conduct **one bounded P06 floating-point-environment/compiler audit** of
   the proposed production build profile. Confirm what nearest-even runtime
   checks actually guarantee, how compiler optimization honors the fenv
   contract, and how unsupported modes fail. Treat a discovered defect as
   a targeted repair, not permission to restart open-ended accuracy research.
2. Review the exact **initial support matrix** for Arch/Debian-like Linux
   x86-64, GCC/Clang and native binary32/binary64/x87-extended format with
   compatible libc/libm. Mark all untested/failed overrides unsupported.
3. Decide explicit **empirical regression acceptance criteria** by family,
   output, domain, compiler and environment. State whether any mathematical
   global bound is actually required; do not present an unproved bound as one.
4. Reconcile existing BBTC **public statuses, zeroing, initialization,
   ownership/concurrency and API/ABI** with the accepted P05–P09 policies.
5. Only following approval of these limited claims, implement/qualify the
   production A1 provider and promote the approved content into the **EB5.2
   candidate** contract. Preserve the sealed EB5.1 baseline and all earlier
   source-evidence records.

**Draft approval state:** NOT ACCEPTED. This document is a bounded technical
handoff and evidence ledger only. It requires project-owner review and is not
an acceptance record, release certificate, or authorization to merge V3 into
production BBTC.
