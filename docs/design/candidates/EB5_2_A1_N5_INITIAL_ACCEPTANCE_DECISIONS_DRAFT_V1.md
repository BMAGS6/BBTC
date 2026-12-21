# BBTC EB5.2 — A1-N5 Initial Production Acceptance Decisions: Review Draft V1

> **REVIEW DRAFT — NOT ACCEPTED.** This document proposes a bounded path from the
> research-only USSA76 A1 `threshold_fma` evaluator to a BBTC-owned C23 model.
> Publishing this draft does **not** approve production code, public ABI, numeric
> guarantees, new platforms, A2, or any alteration to sealed EB5.1 contracts.
> Every item N5-01 through N5-09 requires explicit owner review/approval.

## 1. Provenance and required compatibility

- Repository: `BMAGS6/BBTC`; branch:
  `rewrite/eb5_2_standalone_atmosphere_contract_v1`; evidence baseline:
  `22e6cf9d7cfba0fde940f912837fcc260c29456a` (P06 audit published).
- Accepted mathematical model: A1-N2D scientific decisions **D01–D09**.
- Accepted platform/failure policy: A1-N3 engineering policy **P01–P10**.
- Numerical closure ledger: `EB5_2_A1_N4_QUALIFICATION_EVIDENCE_CLOSURE_DRAFT_V1.md`.
  The ledger and P06 audit are **research evidence**, not accepted production
  certification or proved global error bounds.
- Immutable research candidate: `EB5_2_A1_3_CORRECTED_EVALUATOR_V3/threshold_fma/`.
  Preserve V3 source and all previous manifests, samples, test reports, and
  accepted EB5.1 material. New production files must be distinct.
- Existing public interfaces are authoritative: `include/bbtc/status.h`,
  `include/bbtc/precision.h`,
  `include/bbtc/external_ballistics/atmosphere_sample.h`, and
  `include/bbtc/external_ballistics/atmosphere_provider.h`.

## 2. Proposed normative decisions — none accepted by this draft

### N5-01 — Direct model scope and equations [PROPOSED]

Provide a **direct USSA76 1976 dry lower-atmosphere** evaluator at a native,
represented **geometric altitude** `z` in metres on the closed domain
`0 <= z <= 86'000 m`. Return kinetic temperature (K), absolute pressure (Pa),
dry mass density (kg/m^3), and **formal** sound speed (m/s). Preserve D01–D04
source decimals, exact-input layer selection, the selected 80–86 km geometric
500-m Table 8 piecewise-linear mass-ratio convention, and molecular-scale
`T_m` in density/acoustic equations. Do not add humidity, live weather, winds,
clamping, smoothing, A2 or combined-dispatch behavior. Direct A1 accepts
`86'000 m`; the *future combined dispatcher* assigns that seam to A2 (D06).

### N5-02 — Initial supported runtime/build matrix [PROPOSED]

First qualification target **only** Linux x86-64 with verified compatible
`libc`/`libm`, native radix-two `float` (24 significant bits, 4 bytes),
`double` (53 bits, 8 bytes), and x87 `long double` (64 bits, 16 bytes), using
individually qualified GCC/Clang configurations. The owner-observed reference
machine is Arch Linux, GCC 16.2.1, Clang 23.1.7, glibc 2.44.

Treat the exact compiler/runtime/ABI/flag combination as the **qualification
unit**, not any single format macro or compiler brand. Do not claim universal
Linux support. `-mlong-double-64` and `-mlong-double-128` overrides failed
that runtime's compatibility preflight; they are **unsupported**, not a failed
native x87 result. Binary128, binary64-alias `long double`, Windows, macOS,
other runtimes and architectures require separate future qualification. Reject
unsupported targets explicitly, with no silent conversion to `double`.

### N5-03 — Build and floating-point environment [PROPOSED]

Build only under the verified C23 profile. Require `FE_TONEAREST` at
**initialization and every evaluation**; return an existing BBTC unsupported-
configuration status if the current thread's rounding mode differs.

For the first production candidate, the audit-validated strict compilation
profiles are:

- Common: `-std=c23 -fno-fast-math -ffp-contract=off`, strict warnings.
- GCC: `-frounding-math -ftrapping-math -fexcess-precision=standard`.
- Clang: `-ffp-model=strict`.

Document/test exact optimization levels and actual compiler/runtime versions.
GCC does **not** implement `#pragma STDC FENV_ACCESS`; do not assume the pragma
establishes its contract. Refuse flags or modes the tested profile has not
qualified. The C runtime's `libm` functions do not thereby acquire any
universal correct-rounding guarantee. The caller must not change the floating
rounding mode concurrently with a single evaluation. This requirement applies
to each thread doing evaluations; do not infer thread safety from a process-
initialization check alone. The research V3 driver's entry-only rounding check
is **not** a substitute for a production per-call guard.

### N5-04 — Layer-cutoff initialization and ownership [PROPOSED]

Use separate caller-owned native-precision contexts/tables. During init,
clear the output table first, derive/verify all six thresholds against the
exact represented-native rational rule, check immediate predecessors and
ordering, and publish a ready table **only on complete success**. Neither
hidden mutable globals nor per-call multiword exact comparisons are required
for the initial fast sampling path. The context becomes immutable after
successful initialization and is borrowed during evaluation; it may be shared
read-only by synchronized callers. Its owner must retain its lifetime until
all readers finish. No simultaneous reinitialization, destruction or writing
with readers; no claim of lock-free publication or data-race protection.

### N5-05 — Public C23 interface compatibility [PROPOSED]

Implement native `float`, `double` and `long double` direct functions and
matching contexts in **new** model-specific public header/source files. Use
BBTC naming/Doxygen conventions and existing `bbtc_status_e` values. A
successful direct A1 evaluation populates the **existing**
`bbtc_eb_atmosphere_sample_{float,double,long_double}_t` types; do not create a
second incompatible thermodynamic record. Do not change
`bbtc_eb_atmosphere_provider_*` callback signatures or EB5.1 sample validation.

The existing provider receives a *world-frame position and time*, not a
geometric altitude. A separate, explicit host/application mapping from world
coordinates to reference geometric altitude is required for any A1 provider
adapter. Do not assume a world-up axis, sea-level offset or altitude from a
vector component without an approved mapping contract. The direct evaluator
must remain usable independently of that adapter. No new public `bbtc_status`
values or renumbering of existing codes.

### N5-06 — Failure semantics and precedence [PROPOSED]

For any nonnull result, initialize all sample fields to **positive exact zero**
before validation and retain zero on every error. Proposed deterministic
precedence: (1) null output, context or invalid/unready context ->
`BBTC_STATUS_INVALID_ARGUMENT`; (2) altitude NaN -> `BBTC_STATUS_NAN_INPUT`;
(3) infinity -> `BBTC_STATUS_NONFINITE_INPUT`; (4) finite outside closed
altitude domain -> `BBTC_STATUS_OUTSIDE_DOMAIN`; (5) unsupported runtime ABI or
fenv -> `BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION`; (6) failed physical/numeric
result -> `BBTC_STATUS_NUMERICAL_FAILURE`. Initialization failures must leave
an unusable all-zero context. `-0.0` is accepted as zero altitude. Exact public
status choices/precedence in this paragraph **require owner approval** before
implementation; do not assume research-local enums are public statuses.

### N5-07 — Numerical qualification and regression policy [PROPOSED]

Use the source-fingerprinted independent A1 reference, published independent
pilot, 5,994-input second-seed holdout, 89-input boundary/knot/witness catalog,
existing stress and continuity cases, and their exact-native input handling.
For a *qualified platform profile*, propose the following **empirical
regression-test ceilings** (ULP in order: kinetic T, pressure, density,
formal sound):

| Family | T | p | rho | a |
|---|---:|---:|---:|---:|
| `float` | 4 | 16 | 16 | 4 |
| `double` | 4 | 16 | 8 | 4 |
| x87 `long double` | 4 | 16 | 16 | 4 |

These are **proposed test criteria, not mathematically proved error bounds**.
Record maximum observed ULP and relative errors by family/output/build; do not
silently relax a failed threshold. In addition, require exact rational layer
membership at all cutoff neighbors, correct statuses/zeroing, physical
positivity and finite outputs, 80–86 km knot coverage, documented compiler
flags, and targeted sanitizer/build validation. This proposal does **not**
assert every input is within an envelope, or that source-model accuracy equals
real-atmosphere accuracy. A global guarantee would require separate analysis;
no such guarantee is needed to *propose* this conditional regression policy.

### N5-08 — Promotion and integration gate [PROPOSED]

Do not transplant research V3 files wholesale or edit sealed EB5.1 sources.
After explicit decisions N5-01..N5-07, implement model-specific C23 source,
headers and build integration; use existing sample/provider/status contracts.
Create production-focused tests for initialization, status precedence, sample
values, boundary ownership, strict fenv rejection, and concurrent read-only
sampling. Re-run selected published regression fixtures on the actual
production build. Only then propose the **cumulative EB5.2 candidate contract**
update and model promotion. A2 and any future 86-km combined dispatcher remain
separate gates.

### N5-09 — Research stop / escalation rule [PROPOSED]

Treat A1-N4 plus the bounded P06 audit as sufficient evidence to start the
specified production implementation. No further random holdouts, alternative
floating-point algorithms, higher-precision oracles or additional ABI pursuits
unless a **reproducible correctness defect** or a failed explicit acceptance
requirement justifies a narrowly scoped investigation.

## 3. Owner decision and execution checklist

| Item | Current disposition | Action required |
|---|---|---|
| N5-01..N5-09 | **PROPOSED / UNAPPROVED** | Review each decision; approve or request explicit changes. |
| Public status mapping | **PROPOSED** | Confirm unready context/unsupported fenv codes and precedence before coding. |
| Supported platform profiles | **CANDIDATE** | Accept initial matrix only for tested, documented compiler+runtime+flags. |
| Empirical regression ceilings | **PROPOSED** | Approve as regression thresholds, expressly not global mathematical guarantees. |
| Production A1 integration | **NOT STARTED** | Begin only after approval; qualify new production code separately. |
| A2 / combined model | **DEFERRED** | Preserve existing 86-km seam decision without implementing A2. |

**Approval instruction:** A future explicit owner approval may authorize the
specified engineering plan. Record that approval in a **new versioned accepted
record**, not by retroactively rewriting this draft or the historical research.
Approval of this draft alone must not be described as production certification.
