# EB5.2 A1.3 — Exact Geometric-Altitude Boundary Convention (PROPOSAL)

## Status

**Research candidate, not an accepted BBTC design contract or production API.**
The earlier numerical attribution audit found isolated layer-selection disagreements
between a native floating-point computation of geopotential altitude and the
independent exact-input mathematical model. This package investigates *only*
the layer-selection decision and does not modify V1, V2, the official atmosphere
contract, or the sealed EB5.1 implementation.

## Proposed semantics

Given an input `z` represented exactly by a native C `float`, `double`, or
`long double`, treat that **already-represented binary value as the input**.
The nominal USSA76 constants (SI units) are

- `R_e = 6'356'766 m` effective geopotential Earth radius;
- internal geopotential layer bases `H_b = {11'000, 20'000, 32'000,
  47'000, 51'000, 71'000} m`.

The mathematical map is monotone for the full supported domain:

    H(z) = R_e * z / (R_e + z).

For a boundary `H_b`, solve the inverse **exactly**:

    z_b = R_e * H_b / (R_e - H_b).

Because `R_e > H_b`, for any nonnegative `z`:

    H(z) >= H_b   if and only if   z >= z_b.

Select the highest boundary whose inequality is satisfied; at mathematical
equality, select the **new** layer. Input domain is inclusive geometric
`[0, 86'000] m`; no implicit clamp, epsilon-band, or conversion to a nominal
boundary is permitted.

## Native thresholds and cross-platform correctness

For a particular native binary representation, the mathematically ideal
comparison is equivalent to comparing `z` against the **smallest representable
native altitude on or above `z_b`** (an upward-rounded or *ceiling* threshold):

    z_transition_native = min { native_z : native_z >= z_b }.

Using a merely round-to-nearest native value for `z_b` is insufficient:
it could select the next layer while `z` is still mathematically below `z_b`.
This audit derives all 18 thresholds (6 boundaries × 3 families) using exact
Python `Fraction` arithmetic and independently checks their immediate native
predecessors. `boundary_thresholds.csv` records their exact C99/C23 hex
representations and native mantissa widths.

**Portability:** the emitted hex thresholds are reference evidence for the
current native floating-point ABIs, *not* hardcoded cross-platform constants.
`long double` may be extended precision, binary128, or equal to double on
other supported platforms. The eventual production design must either
regenerate and validate per-format constants or select a demonstrably exact
and portable comparison implementation. A raw rounded-geopotential comparison
will not satisfy this proposed semantic rule at all test inputs.

## Distinction between numerical and physical continuity

A disagreement in the selected layer does not by itself establish a visible
pressure, density, or temperature discontinuity. The neighboring layer
formulas are constructed to be continuous in the ideal model, but native
implementation rounding may produce small jumps. Those output continuity
and error-tolerance questions are **separate pending acceptance gates**.

## Evidence and limitations

1. `boundary_cases.csv`: 126 precisely reconstructed binary inputs (six
   boundary locations, seven offsets, three native families), comparing
   native rounded `H(z)` layer selection to exact rational selection.
2. `boundary_thresholds.csv`: 18 independently proved ceiling thresholds,
   with each immediate predecessor checked to lie strictly below the exact
   mathematical boundary.
3. `stress_layer_summary.csv`: 12 GCC/Clang × `-O0`/`-O2` × family summaries
   on the existing committed 9,300-vector A1 stress dataset. All inputs obey
   the derived ceiling-threshold rule. The historical native-H comparison has
   isolated near-boundary disagreements.
4. Existing evaluator sources and numerical outputs are **not changed**.
   Stage-error and atmospheric numerical tolerances are not accepted.

### Recommendation

Accept the **semantic convention** of ideal conversion at the exact native
input, and choose the layer beginning at the boundary. Then perform one
focused continuity/accuracy review of a proposed implementation and close
A1 instead of expanding indefinitely into alternative numeric algorithms.
