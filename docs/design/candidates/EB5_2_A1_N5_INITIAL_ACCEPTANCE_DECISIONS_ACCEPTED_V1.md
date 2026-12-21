# BBTC EB5.2 — A1-N5 Initial Production Acceptance Decisions: Accepted Record V1

> **ACCEPTED ENGINEERING PLAN N5-01–N5-09; NOT PRODUCTION CERTIFICATION.**
> This record authorizes implementation and qualification of a *new* BBTC-owned
> C23 dry USSA76 lower-atmosphere provider. It does not certify an existing
> production implementation, establish global mathematical error bounds,
> approve A2, alter EB5.1, or freeze a new released public ABI.

## 1. Approval provenance

- **Owner disposition:** In the project conversation on **2026-12-21**
  (America/New_York), following publication of the nine-item A1-N5 draft,
  the owner stated: **“Alright, I am satisfied with that and it has been
  pushed. So, let's move on. What are the next steps? What do I do now?”**
  This record interprets that affirmative instruction *in context* as approval
  to proceed with **N5-01 through N5-09 as proposed**. It is not a cryptographic
  signature, nor evidence that production code has passed acceptance tests.
- **Exact reviewed proposal:**
  `docs/design/candidates/EB5_2_A1_N5_INITIAL_ACCEPTANCE_DECISIONS_DRAFT_V1.md`.
- **Draft publication commit:**
  `7f0ad92ff6a822236df26314ad06f79ff1beed90`.
- **Branch:** `rewrite/eb5_2_standalone_atmosphere_contract_v1`.
- **Earlier approved foundations:** A1-N2D D01–D09 and A1-N3 P01–P10.
- **Evidence reviewed for planning:** A1-N4 numerical closure draft, bounded
  P06 fenv audit, native ABI/lifecycle/sanitizer experiments and independent
  full-output holdouts; all remain evidence, not production certificates.
- **Preservation:** Do not edit the historical decision draft, sealed EB5.1
  contracts, V3 research sources or previous research reports. Any substantive
  amendment requires a new versioned decision and owner review.

## 2. Approved decision register

The following decisions are accepted **as written in the published draft**;
this summary is a navigation aid and does not supersede that wording.

| ID | Disposition | Authorized engineering requirement |
|---|---|---|
| N5-01 | ACCEPTED | Direct dry A1 at represented native geometric `0..86,000 m`; four thermodynamic/formal-acoustic outputs; D01–D04 and D06 preserved. |
| N5-02 | ACCEPTED | Initially qualify documented Linux x86-64 GCC/Clang + compatible libc/libm profiles using native binary32, binary64, and x87 extended `long double`; no alternative ABI claims. |
| N5-03 | ACCEPTED | C23 strict floating-point build profiles; require `FE_TONEAREST` at initialization and **each evaluation**; reject unsupported runtime/modes. |
| N5-04 | ACCEPTED | Caller-owned, per-precision, zero-on-failure transactionally initialized six-threshold context; immutable borrowed read access after success. |
| N5-05 | ACCEPTED | New direct-A1 model-specific C23 public header/source; reuse existing BBTC atmosphere sample, status and precision contracts; do not change EB5.1 provider callbacks. |
| N5-06 | ACCEPTED | Deterministic public failure precedence and positive-zero output; invalid/unready contexts map to `BBTC_STATUS_INVALID_ARGUMENT`, unsupported ABI/fenv to `BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION`, with remaining mapping per draft. |
| N5-07 | ACCEPTED | The specified per-family/output ULP envelopes become **profile-qualified empirical regression-test ceilings**, **not proven global error bounds**. |
| N5-08 | ACCEPTED | Production implementation, build integration, focused tests and subsequent contract-promotion review are distinct from this policy approval. |
| N5-09 | ACCEPTED | Stop further exploratory numerical research absent reproducible correctness defects or unmet explicit requirements. |

## 3. Explicit limits and next production checkpoint

1. **No production source is approved by this record.** A1 must be implemented
   and tested in new library sources; the V3 research evaluator remains frozen.
2. **Initial scope is direct geometric-altitude sampling.** The future mapping
   from world-frame position/time to geometric altitude is a separate adapter
   contract. No implicit world-up, sea-level coordinate, weather, or A2 policy.
3. **No changes to existing EB5.1 sample/provider/status ABI.** The public
   `bbtc_eb_atmosphere_sample_{float,double,long_double}_t` is the result type.
4. **Production compiler and runtime remain conditional.** Carry P06 compiler
   caveats, strict flags, ABI and `libm` checks into production qualification.
5. **Next implementation sequence:** introduce and review native direct-A1
   context/header API; implement transactional cutoff initialization and
   per-call fail-closed validation; add the standalone thermodynamic evaluator;
   register compiler flags and tests; run exact-native regression and sanitizer
   qualification; only then propose integration/contract acceptance.
6. **Research stop rule remains binding.** Additional sampled accuracy work
   requires a new demonstrated defect or explicit acceptance failure.

**Status:** N5-01–N5-09 approved as initial engineering decisions. Public A1
implementation, released platform support and cumulative EB5.2 candidate
contract promotion remain **PENDING**.
