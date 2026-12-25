# Drag-1b3b — Checked caller-supplied Cd(Mach) adapter

**Status:** implemented integration *boundary*, not reference-drag source qualification.
**Expected base:** `ff12689`, branch `feature/eb_drag_models_1b`.
**Production dataset change:** none. No historical coefficients are embedded, and all catalog
`built_in_available` flags remain false / qualifications remain `UNQUALIFIED`.

## Why this milestone exists

Drag-1a established stable reference-model identities, audit-only metadata, and
strict validation of positive, monotonically indexed historical table records.
Drag-1b0 compared the nine apparent Cd/Mach datasets against independently
preserved JBM sources and identified a separate, velocity-indexed historical
GL G-function whose legacy Mach axis is defective. Drag-1b1 added a checked,
unit-agnostic piecewise-linear numerical evaluator for each native scalar.
Drag-1b2a/b0 characterized floating-point error and preserved reproducible
cancellation evidence. Drag-1b3a established a fail-closed offline provenance
preflight; passing it deliberately does not qualify or redistribute any data.

This milestone composes the **already-reviewed structural validator** and the
**already-reviewed numerical evaluator** to interpret *caller-supplied*
records as dimensionless `Cd(Mach)`, without assuming any built-in model is
ready for production.

It is deliberately a modest step: no scientific rewrite of the interpolator,
no new physics force law, no built-in arrays, no network downloads, no ballistic
coefficient conversion, no firearm/trajectory parameter inference.

## Background: JBM and Fr. Frog (secondary contextual source)

Relevant source reading only:

- JBM candidate source manifest and independent numerical comparison:
  `docs/design/DRAG_1B0_UPSTREAM_NUMERIC_COMPARISON.md`; origin leads at
  `https://jbmballistics.com/downloads.html`.
- Fr. Frog, *A Short Course in External Ballistics*:
  `https://www.frfrogspad.com/extbal.htm`, specifically the section on
  ballistic coefficients and contemporary drag models. It emphasizes that
  a ballistic coefficient is **relative to a specific reference drag model**,
  that standard meteorological conventions matter, and that individually
  characterized Cd-versus-Mach behavior is conceptually distinct from a
  fixed, model-relative BC.

Those observations support three NON-NEGOTIABLE software boundaries:

1. The quantity tag `BBTC_EB_REFERENCE_DRAG_QUANTITY_CD` is required for
   the Cd adapter, and `HISTORICAL_G` is rejected. G-functions are not Cd.
2. No G1/G7/other reference identity can be inferred from a table or from a
   ballistic coefficient. There is no model-selection or BC-conversion API.
3. No standard atmosphere, reference area, physical shape, measured drag
   validity, or scientific qualification is inferred from a numerical array.

Fr. Frog is a useful explanatory reference, **not primary provenance for
canonical arrays, redistribution rights, physical measurement uncertainty,
or a numerical license to promote a built-in reference model**. The JBM data
match is a source-identity finding, not physical qualification.

## Public API

Header: `include/bbtc/external_ballistics/reference_drag_cd_table.h`.

Three exported, independent native-family evaluators:

- `bbtc_eb_reference_drag_cd_table_evaluate_float`
- `bbtc_eb_reference_drag_cd_table_evaluate_double`
- `bbtc_eb_reference_drag_cd_table_evaluate_long_double`

All functions accept, in order:

1. A required explicit physical quantity enum, exactly `QUANTITY_CD`.
2. A borrowed `bbtc_eb_reference_drag_node_<family>_t[]` array.
3. Its validated number of records, minimum 2.
4. A native dimensionless Mach query.
5. A required native output pointer to a dimensionless Cd.

The existing drag node type contains `mach` and `ordinate`, not a new array of
coefficient storage. We reuse these types to avoid duplicate ownership and
data conversion. The quantity enum is only an *assertion by the caller*;
the library cannot independently determine whether arbitrary uploaded numbers
really represent Cd. A future data-bound object may attach authenticated
provenance, but this API does not pretend one exists today.

The adapter does NOT take a `bbtc_eb_reference_drag_model_e`: selecting G1, G7,
or GL by historical identity would imply a runtime built-in dataset that has
not passed its scientific release gate.

## Operational pipeline and invariants

The algorithm, repeated independently in each native family, is:

1. Reject a null output; initialize any nonnull output to **positive zero**.
2. Check pointer, record count and byte extent before reading records.
3. Reject any quantity enum other than dimensionless Cd, including unknown
   enum values and the known historical G type.
4. Reject a NaN request before validating table contents.
5. Invoke `bbtc_eb_reference_drag_table_validate_<family>` on **every node**.
   This rejects NaNs, infinities, negative Mach, zero/negative ordinate,
   duplicated/descending Mach. The table is never repaired or reordered.
6. Reject infinite query and finite query outside `[mach_min, mach_max]`.
7. Binary search neighboring valid knots. Invariant throughout:
   `0 <= lo < hi < count`. The loop terminates when `hi - lo == 1`.
8. Copy exactly two bracket nodes into a stack-allocated array of the
   *different*, native-family numerical type. This is a **memberwise value
   copy**, never a pointer cast: identical-looking C structs are not
   automatically compatible types for strict aliasing or layout purposes.
9. Call the existing `bbtc_numeric_linear_table_evaluate_<family>` with two
   points and the original native Mach. Do not duplicate FMA/overflow logic.
10. Check for a finite, strictly positive evaluated Cd. Publish it to caller
    only after the entire call has succeeded.

An exact node hit receives exactly its stored finite positive ordinate from
the generic interpolation kernel. Both endpoints are included; extrapolation,
clamping, and coefficient-model guessing are prohibited.

The output is **transactional**: any error leaves a nonnull destination at
positive zero. In particular, a numerical failure cannot expose an
out-of-contract negative or zero coefficient.

The `nodes` storage is borrowed and immutable for the duration of the call.
There is no allocation, file I/O, global mutable state, hidden source lookup,
or persistent borrowing. Calls are reentrant if the caller holds tables stable.
The output must not alias an input object. The implementation cannot verify a
fabricated pointer, an incorrect allocation length, or concurrent mutation.

## Explicit error precedence

| Rank | Condition | Status |
|---:|---|---|
| 1 | Null output/nodes, `count < 2`, impossible byte extent | `INVALID_ARGUMENT` |
| 2 | Quantity not exactly `CD` | `UNSUPPORTED_MODEL_OR_OPTION` |
| 3 | NaN query | `NAN_INPUT` |
| 4 | Any invalid table record, full established validator precedence | Corresponding table-validation status |
| 5 | Infinite query | `NONFINITE_INPUT` |
| 6 | Finite query outside table's closed Mach domain | `OUTSIDE_DOMAIN` |
| 7 | Interpolation failure or computed nonpositive Cd | `NUMERICAL_FAILURE` |

The table validator itself prioritizes any NaN over any infinity, then
unphysical node domains, then nonascending Mach. Thus a table domain error
outranks an **infinite** query, while a **NaN** query outranks table errors.
This explicit ordering differs from the generic numerical API's combined
input precedence; it is an adapter contract, not an accidental side effect.

`BBTC_STATUS_SUCCESS` means only that the **declared** Cd table passes
structural constraints and the numerical evaluation returned finite positive
Cd. It does **not** authenticate measured aerodynamic data or give permission
to use historical built-in reference tables.

## Accuracy and performance

The operation takes O(count) to validate the whole table and O(log count) to
select a segment, followed by O(1) two-node interpolation. We accept repeated
validation for this milestone: it is safer to pay linear cost than cache
unvalidated assumptions about mutable borrowed memory. A future deliberately
validated immutable-table type may optimize repeated queries with a separate
lifetime and validation-invalidation contract; performance should be measured
before doing so.

The adapter inherits Drag-1b1's native precision and Drag-1b2's measured
limitations. It does not perform additional rounding in type conversions or
convert long double through double. Its validation does NOT establish that
piecewise-linear interpolation is scientifically adequate near sharp physical
drag transitions; that is a separate per-source question.

The representative test values `0.25`, `0.50`, `0.75`, etc. are synthetic exact
binary fractions and are **not extracted from any JBM or Fr. Frog table**.
They test composition contracts, not physical fidelity. Tests under large
exponent scales remain owned by the generic numerical kernel and exact-rational
oracle. No numerical accuracy claim for any historical dataset is made here.

## Regression and acceptance

- `tests/test_eb_reference_drag_cd_table.c` runs equivalent black-box tests
  for float, double, long double, with exact knot and midpoint values,
  multi-segment lookup, nonmutation, invalid storage/count, rejected quantity
  tags, NaN/infinity precedence, invalid unused rows, disallowed nonpositive
  ordinates and negative Mach, duplicate/descending knots, and domain bounds.
- `tests/test_eb_reference_drag_cd_table_cpp.cpp` is a C++11 client, checking
  the function pointer signature and linking a real native-double call into
  the C library. No C++ implementation or dependency is added to `bbtc::bbtc`.
- `tests/CMakeLists.txt` registers native C and optional C++ regression tests.
- `CMakeLists.txt` lists the new header and source in the base library.
- `include/bbtc/external_ballistics.h` exposes this public contract.

Acceptance calls for GCC and Clang, Debug and Release, the full CTest matrix,
`git diff --check`, and inspection of warning/sanitizer output if available.
Even a completely green matrix proves the API implementation and tested
cases, not scientific validation of a historical standard projectile.

## Deferred, intentionally

- Importing, copying, or redistributing third-party reference coefficient
  tables, or automatically setting catalog availability/qualification flags.
- Converting a model-relative BC into Cd, form factors, sectional-density
  interpretation, and meteorological standard conversion.
- Using historical `GL` as Cd(Mach), repairing its malformed old axis, or
  silently extrapolating or resampling that historical G-function.
- Connecting the adapter to an aerodynamic force/moment provider or applying
  it to a projectile/trajectory model.
- An immutable validated-table fast path, caches, and further generic
  interpolation-algorithm research without a demonstrated requirement.

**Exit gate:** an explicit, checked Cd(Mach) caller-supplied integration path
exists; *no* built-in named drag model is silently qualified or enabled.
