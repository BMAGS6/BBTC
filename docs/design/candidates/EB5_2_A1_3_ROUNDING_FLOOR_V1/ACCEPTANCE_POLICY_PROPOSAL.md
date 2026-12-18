# EB5.2 A1.3 — numerical acceptance policy, Candidate V1

**Status: UNACCEPTED.** This research note is not an update to
`docs/design/BBTC_EXTERNAL_BALLISTICS_DESIGN_CONTRACT.md` and must not be
mistaken for a passing test of BBTC's unimplemented atmosphere model.

## What we have verified

- 46 independent lower-atmosphere reference checkpoints, 70-digit Decimal
  arithmetic, and 6 scientific test groups (A1 Oracle V1).
- 414 exact native **input** altitudes (`nextafter*`), of which 404 are
  within the 0–86,000 m geometric model domain (A1 Native Precision V1).
- 12 per-family/per-output representational rounding summaries, each checked
  against the 0.5 ULP theoretical limit (this package).
- Standard reference values use the **defining equations**, with the
  molecular-scale/kinetic temperature distinction preserved; historical
  printed table values are separate, rounded cross-check evidence.

## Proposed acceptance comparisons once C production exists

1. **Structural tests first.** The direct evaluator must return the correct
   status; every failure with nonnull output must leave an exact all-zero
   four-field result. NaN precedes infinity and physical-domain checks
   according to the accepted contract's final validation order. Verify no
   heap allocation, networking, or mutable global dependence.
2. **Compare exact binary inputs.** Input must be reconstructed in its own
   native family; no hidden `double` conversion for the long-double family.
   Compare to the independently computed Decimal oracle **at that exact input**.
3. **Value comparisons.** Report (a) signed/absolute difference from Decimal
   oracle, (b) error in ULPs of the correctly rounded expected output,
   (c) relative error, and (d) worst offending case. Do not use one fixed
   absolute tolerance for temperature and very small pressure/density.
4. **Separate error sources.** Output quantization is theoretically <=0.5
   ULP in nearest-even arithmetic. Computation and `libm` errors are additional
   and must be measured on at least GCC and Clang with relevant build profiles.
   A tolerance expressed in ULPs is a **candidate bound**, not an entitlement
   to any number of wrong digits.
5. **Boundary status.** Exact 0 m and 86,000 m are valid for the lower model.
   The immediate representable neighbor below 0 and above 86,000 m must return
   OUTSIDE_DOMAIN for all three families. Other out-of-domain native cases
   must match the exact `domain` column in the A1 reference.
6. **Boundary continuity.** Test values on both sides of every geopotential
   layer junction and all 80–86 km molecular-weight knots. Continuity must
   be assessed against the analytical *physical jump / slope* expected for
   the given spacing. A strict monotonicity requirement over every adjacent
   binary float is not meaningful if the physical change is far below one
   representable output ULP.
7. **Cross-platform behavior.** Tests must read `FLT_RADIX`, `*_MANT_DIG`,
   exponent and storage metadata on the target. `long double` may be 64-bit,
   80-bit-extended or binary128 depending on ABI; source values and tolerances
   must not depend on the build machine having x86 extended precision.
8. **Source limitations.** Source-table rounding, atmospheric approximation,
   and kinetic-versus-molecular-temperature semantics cannot be disguised as
   C arithmetic error or repaired by loosening tolerance thresholds.
9. **Formal acoustics.** The lower reference's formal sound-speed coefficient
   is an evaluable numerical output, but continuum-acoustic applicability at
   the upper boundary remains a separate scientific question. Do not claim
   physical applicability simply because numerical output passed.

## What is NOT yet accepted

**There are no numerical maximum-ULP or relative-error thresholds for BBTC's
future C implementation yet.** Choosing 2, 8, 32, or 100 ULP without a real
native evaluator benchmark is guesswork. The next step is to build an
*unaccepted* C23 evaluation prototype alongside the Decimal oracle and measure
actual error under GCC, Clang, strict and sanitizer profiles. Then propose
quantity-specific and family-specific thresholds with supporting worst-case
and sensitivity evidence. The prototype should not enter production until
its design contract is accepted.

## Follow-up A1.3 decision gate

A1.3 can close only after the candidate implementation errors and exceptional
behavior are measured and justified across the agreed toolchains. At that
point, integrate only the accepted numerical/diagnostic rules into the
cumulative master contract. Do not alter the sealed EB5.1 public records.
