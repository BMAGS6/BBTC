# EB5.2 A1.3 — V2 algorithm audit, numerical evidence, and limitations

**Status:** experiment only. Never merge into production external-atmosphere
interfaces or append an accepted contract on the basis of these observations.

## What was held invariant

The C functions keep V1's native input/output types, C23 literal suffixes,
scientific constants, geometric-to-geopotential conversion, geopotential
layer choice, molecular-mass Table 8 knot interpolation, kinetic temperature,
density equation, formal sound-speed equation, failure status ordering, and
exact-zero output on all errors for nonnull output pointers. The test-driver
protocol is the same. The seven lower geopotential layer bases are unchanged.
Both strategies are deterministic, stateless, offline and heap-free.

The only deliberate numerical change is the **pressure base computation**.
Changes in mass density are expected because density is proportional to
pressure (with unchanged constants and molecular-scale temperature).

## Experiment A — sum logarithmic pressure contributions

The mathematical identity `P = P0 * product_i(r_i)` equals
`P = P0 * exp(sum_i(log(r_i)))` in exact arithmetic. In C floating-point
arithmetic the rounding paths differ: the sum of native logarithmic terms
can accumulate and cancel errors, and a final large-magnitude exponential
must round. We therefore cannot assume that "one exp is better than many."

**Observed:** in the original 404-supported-native-vector dataset, the worst
ULP values across all outputs were larger than V1 for all three families.
This experiment is retained as evidence but **not recommended for promotion**.

## Experiment B — high-precision derived layer-base states

The source's *nominal constant model* implies a single base state at each
geopotential boundary. We recompute seven temperatures and seven pressures
with the A1 70-digit scientific oracle and emit decimal literals with 43
significant digits; C23 then rounds each literal to its native floating type.
The tables are `static const` within each experimental evaluator. They are
immutable; no global mutable history, network data or uninitialized state.

The derived constants are **not independent measurements** and not claimed
to reproduce printed table rounding. In fact, derived high-precision layer
pressure numbers are a *component of the existing oracle*; this reduces
some implementation rounding but does not constitute an independent external
model validation. `verify_boundary_constants.py` confirms the source
provenance and coefficient equality rather than testing physics by itself.

**Observed:** worst-case float and double errors improved. Long-double
maximum ULP worsened somewhat. This suggests a precision-dependent strategy
or further investigation, **not** acceptance of a hybrid by fiat.

## What the automated tests actually establish

- The 414 native inputs (404 supported, 10 outside) report expected statuses.
- Four atmospheric outputs are compared to the independent decimal reference
  evaluated at the *exact native* binary input for each strategy/compiler.
- The same deliberately loose 0.1% gross-discrepancy alarm as V1 remains in
  place. This is **not** a final numerical tolerance.
- GCC and Clang each pass at `-O0` and `-O2` on the reference x86 host.
- GCC/Clang ASan/UBSan checks pass for both strategies. ASan and UBSan cannot
  establish model validity or numerical error bounds.
- One original 48-row report plus two candidate 48-row reports produce a
  96-row summary comparison; it analyzes maxima, not pointwise differences.
- The many decimal digits are arithmetic reference precision, **not** real
  atmospheric physical accuracy or uncertainty bounds.
- The 80–86 km Table 8 interpolation is a still-provisional BBTC convention.

## Outstanding acceptance gates

1. Extend the native input set beyond the original 414 cases: denser
   deterministic stratified values per geopotential layer and focused
   `nextafter*` neighborhoods around both geometric 80 km knots and precise
   geopotential boundaries. Keep new input vectors **separate** from the
   preserved A1.2 reference file; don't rewrite existing accepted evidence.
2. Examine the error budget by contribution: input representation, altitude
   conversion, temperature-base representation, exponential/log1p evaluation,
   and final product/density calculation.
3. Confirm continuity and correct layer selection at boundary inputs across
   precision families, not just the 0 and 86 km domain endpoints.
4. Cross-check at least one more ABI/math library and measure cost. This
   host's 80-bit padded long double is not the universal C `long double` ABI.
5. Establish per-family, per-quantity thresholds with rationale and source
   rounding separately accounted for. Only then accept a production method.
6. Review the primary source 80–86 km tabular ambiguity and the handoff into
   the 86–1000 km upper-atmosphere model. Do not claim A1 closure before that.

**License:** all experiment code belongs to the BBTC custom source-available
project. Do not copy third-party implementations or unreviewed datasets.
