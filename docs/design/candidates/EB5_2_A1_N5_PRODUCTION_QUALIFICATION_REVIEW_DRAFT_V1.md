# BBTC EB5.2 — A1-N5 Direct Production Qualification: Review Draft V1

> **REVIEW DRAFT — NOT AN ACCEPTED RELEASE CONTRACT OR PLATFORM SUPPORT
> CERTIFICATE.** This record inventories the opt-in C23 direct-A1 candidate
> and its observed qualification evidence. Publishing it does not turn finite
> regression ceilings into global error bounds, enable A1 by default, approve
> A2, or amend sealed EB5.1 interfaces.

## 1. Scope and provenance

- Repository: `BMAGS6/BBTC`; branch
  `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
- Production source checkpoint:
  `c12c05b8150bea09b4013ed05bcad1424166035b`.
- Strict GCC independent-consumer fixture correction:
  `1609978e4606636aa5edc31c6fee7d1c3898a8e2`. This changes only
  `tests/consumer/main.c`; the A1 implementation is unchanged.
- Approved engineering decisions: A1-N2D D01–D09, A1-N3 P01–P10, and
  A1-N5 N5-01–N5-09. N5-08 separates implementation and qualification
  from subsequent cumulative-contract promotion.
- Historical research: the original V3 evaluator, independent A1-N4 oracle,
  P06 floating-environment audit, and their SHA-256 manifests remain
  untouched. Earlier V3 research conclusions are not production certificates.

The new `BBTC_ENABLE_USSA76_A1` option defaults to OFF. When enabled, the
direct-A1 functions accept native represented geometric altitudes on the
closed `[0, 86'000]` metre domain. They return the existing four-field EB5.1
atmosphere sample in native `float`, `double`, or x87-style `long double`.
The functions are not a world-coordinate atmosphere provider, A2 evaluator,
weather model, or combined 86 km dispatcher. The formal sound-speed output
does not certify continuum-flow applicability near the upper endpoint.

## 2. Evidence inventory

The project owner reported the following executions on Arch Linux x86-64.
GCC 16.2.1 and Clang 23.1.7 are visible in the supplied build output;
the previously reported current glibc profile was 2.44. No independent
access to the owner's full local qualification logs is claimed here.

| Evidence | Observed result | What it establishes |
|---|---|---|
| `EB5_2_A1_N5_PRODUCTION_REGRESSION_V1/` source manifest | Three files passed `sha256sum --check SHA256SUMS` | Runner, bridge, and README match the committed package |
| Frozen independent second-seed catalog | 5,994 exact native inputs per compiler/optimization configuration | Previously published oracle and catalog are reused with fingerprint checks, without running V3 as the production candidate |
| Production GCC/Clang, `-O0`/`-O2` runner | Four PASS records; 5,994 requests and four outputs per configuration; zero accepted-ceiling exceedances | 23,976 evaluated inputs and 95,904 finite output comparisons against the independent mathematical oracle on the tested profiles |
| Owner's outside-repository numerical log | `$HOME/BBTC_Research/A1_P1_production_regression_v1.log` passed its sidecar SHA-256 check | Owner-reported digest and the 12 distinct family/output maxima appear below; the full log was not independently fetched |
| Opt-in GCC and Clang Debug full builds | 58/58 CTests passed for each compiler | Existing tests and both new A1 tests passed under each local Debug build |
| GCC sanitized focused build | 2/2 A1 CTests passed with previously configured AddressSanitizer and UndefinedBehaviorSanitizer flags | Targeted C23 A1 source and contract checks passed under this instrumented local build |
| A1 contract/concurrency test | Three non-nearest modes rejected for each native family; four immutable-context readers each sampled 2,048 inputs per family | Public failure precedence, positive-zero errors, transactional init failure, and concurrent read-only reuse were exercised |
| Independent strict GCC consumer build | One independent-consumer runtime test passed after the one-field initializer correction | The previously observed GCC `-Werror=missing-braces` fixture failure was repaired locally |
| GitHub Actions push CI for `1609978` | Run 249 completed successfully: Strict GCC, Strict Clang, AddressSanitizer, and UndefinedBehaviorSanitizer all passed | The committed default-option build and independent consumer path are green on GitHub's runners |

The owner reported this SHA-256 of the complete outside-repository log:

`bbe4381a7fee3a5783730051a7125e74dcda86fb8ff1ff816cd62aa1e2e0c0d6`

All four compiler/optimization configurations reported the **same 12
family/output summary maxima**, relative maxima, and corresponding witnesses
in their 48 `RESULT,` rows. This equality of summaries does not establish
bitwise identity for every evaluated output across builds. Quantities below
are kinetic temperature (T), pressure (p), density (rho), and formal sound
speed (a). Each maximum is an observed finite-sample error in output ULP;
the ceilings are accepted *profile-specific regression thresholds*, not
global mathematical bounds.

| Native family | Output | Max ULP | Max relative | Ceiling ULP | Max-ULP witness category and exact-native hex |
|---|---|---:|---:|---:|---|
| `float` | T | 2.2384773 | 1.74357E-7 | 4 | `new_stratified:0x4f7e7fp-6` |
| `float` | p | 7.0759452 | 4.81763E-7 | 16 | `regression_mass_knot:0x13c69p+0` |
| `float` | rho | 8.3010590 | 5.23843E-7 | 16 | `new_stratified:0x9f0e9bp-7` |
| `float` | a | 1.1321132 | 1.23319E-7 | 4 | `new_stratified:0x9d927fp-7` |
| `double` | T | 1.7921856 | 2.60271E-16 | 4 | `regression_mass_knot:0x27cb7fffffffp-29` |
| `double` | p | 9.5371252 | 1.07674E-15 | 16 | `regression_layer_cut:0x8c3cfc3f1182dp-35` |
| `double` | rho | 6.8793253 | 1.04936E-15 | 8 | `new_near_cut:0x158588aeb80ec3p-39` |
| `double` | a | 1.5495162 | 2.92521E-16 | 4 | `new_stratified:0x4236ce1676725p-34` |
| x87 `long double` | T | 1.5804878 | 1.12638E-19 | 4 | `regression_mass_knot:0x280a00000000001p-41` |
| x87 `long double` | p | 7.3849636 | 5.36102E-19 | 16 | `regression_mass_knot:0xa7f7fffffffffffp-43` |
| x87 `long double` | rho | 8.1092103 | 4.82032E-19 | 16 | `regression_mass_knot:0xa7f7fffffffffffp-43` |
| x87 `long double` | a | 1.0812739 | 1.07084E-19 | 4 | `regression_mass_knot:0x13a7400000000001p-44` |

The closest observed approach to a ceiling was double density:
`6.8793253 / 8` ULP. The complete 48-row log, not this condensed table,
remains the source for build-by-build empirical details. A maximum relative
error need not occur at the maximum-ULP witness.

## 3. CI and provenance boundary

The push of `c12c05b` had one failing default-option CI job: Strict GCC's
independent consumer rejected a pre-existing nested `{0}` initializer at
`tests/consumer/main.c:2071` under `-Werror=missing-braces`. The parent
`aa2c439` run failed at that same step. Strict Clang, AddressSanitizer, and
UndefinedBehaviorSanitizer jobs passed. Commit `1609978` fixes that
fixture with explicit zero vectors. The subsequent
[GitHub Actions CI run 249](https://github.com/BMAGS6/BBTC/actions/runs/50995134849)
completed successfully on `1609978e4606636aa5edc31c6fee7d1c3898a8e2`;
all four job conclusions were independently checked.

GitHub CI currently configures `BBTC_ENABLE_USSA76_A1=OFF` by default.
A green CI result verifies the existing default build and consumer path; it
does **not** re-run the opt-in production numerical regression. The owner's
opt-in GCC/Clang builds and independent runner provide that distinct evidence.
No general Linux, alternate `long double` ABI, or unrelated libc/libm profile
is qualified by these observations.

## 4. Candidate disposition and next decisions

**Proposed review disposition:** the opt-in direct A1 candidate has sufficient
reported evidence to enter a bounded public API and cumulative EB5.2 contract
review for the specifically tested Arch Linux profiles. This is a proposal,
not an approval or release. Before converting it into an accepted record:

1. Review the new public header's context lifetime, immutable sharing,
   failure precedence, build-option availability, and C/C++ consumer use.
   Do not infer support for arbitrary flag combinations from the tested
   profile.
2. Decide whether to promote the *bounded direct-A1 portion* into a new
   cumulative EB5.2 candidate revision. Preserve earlier contract candidates
   as historical documents. A2, world-altitude mapping, combined dispatch,
   live weather, and universal acoustic claims remain separate work.

No numerical-algorithm redesign or additional random holdout is indicated by
the passing evidence. A demonstrated regression or unmet explicit requirement
would justify a focused follow-up under N5-09.
