# Drag-1b1: checked, native-precision piecewise-linear table interpolation

**State:** numerical infrastructure candidate; not drag model qualification.
**Expected base:** commit `d1c1d06`, branch `feature/eb_drag_models_1b`.
**Scope:** numerical interpolation, type discipline, safety contracts and tests.

## Why this component is unit-agnostic

Drag-1a introduced a catalog of historical *names*, with separate source
quantity and qualification states. Drag-1b0 compared those historical files to
independently acquired candidate upstream text. Neither milestone produced a
scientifically authorized runtime reference curve.

Nine candidate source pairs agree numerically. The legacy GL file remains
invalid: it has a duplicated x coordinate, original-order inversions, and
historical velocity-indexed G-function ordinates, which are not dimensionless
Cd(Mach). The documented audit must remain immutable. **Do not turn GL into a
Cd table by sorting, filling in missing Mach, or relabeling the ordinate.**

This milestone provides a minimal, independent numerical kernel whose axes are
uninterpreted numeric quantities. A future domain-specific adapter could
consume qualified Cd(Mach) data with dimensionless x/y, or independently
qualified G(v) data with velocity and historical retardation-function units.
It would have to define the appropriate units and laws *outside* this kernel.

## Public interface and invariants

Header: `include/bbtc/numerics/linear_table.h`.
Implementation: `src/numerics/linear_table.c`.

- Exactly three function families are exported, with float, double, and long
  double nodes, query, intermediate computations, and output; the long-double
  path never converts through double.
- Input is a borrowed array of at least two **finite** (x,y) nodes. x must
  increase strictly; y may have either sign or be zero. The caller chooses
  the physical units of x and y, consistently across the table.
- The query is finite and must fall inside the closed interval spanning the
  first and last x values. Out-of-domain queries fail; they are never clamped.
- Exact endpoint and interior-node hits return the stored ordinate unmodified
  (including an observable negative zero).
- No interpolation mode is inferred from model names or table contents.
  Piecewise-linear interpolation is the *only* implemented method.
- Each call validates every node before querying. Binary search is O(log n)
  after O(n) input validation; there is no unsafe cached-validation shortcut.
- Input arrays remain caller-owned; no copies, allocations, background
  conversions, file I/O, or persistent pointer retention exist.
- Calls are reentrant/thread-safe provided the caller does not modify the
  borrowed array during the operation.

### Mathematical contract

For adjacent nodes `(x0,y0)`, `(x1,y1)`, where `x0 < x < x1`:

```
t = (x - x0)/(x1 - x0)
y(x) = y0 + t*(y1 - y0)
```

This is a local first-degree polynomial, continuous at knots but generally
not continuously differentiable at them. It is not a spline or a physical
interpolation prescription for a specific source. The user of this utility
must separately decide whether piecewise-linear interpolation meets its
scientific error budget, especially near sharp transonic transitions.

### Floating-point and overflow policy

1. All expressions use the requested native scalar family.
2. Exact knot hits return *before* arithmetic and preserve the stored value.
3. Normally use a fused multiply-add (`fmaf`, `fma`, `fmal`) to reduce one
   rounding at the interpolation stage.
4. Before evaluating `x1 - x0`, conservatively detect opposite-sign
   operands that could overflow using `x1 >= MAX_FINITE + x0` (when
   `x0 < 0 < x1`). The comparison itself does not overflow. For this case,
   compute the interpolation fraction from half-scaled coordinates rather
   than evaluating the unrepresentably large span. Small intervals remain
   unscaled to avoid underflow of adjacent subnormal coordinates.
5. Before evaluating `y1 - y0`, likewise detect potentially overflowing
   opposite-sign ordinates, including the reverse-sign case. Use the convex
   combination `(1-t)*y0 + t*y1` in that case; otherwise use FMA.
6. Reject nonfinite computed results with `BBTC_STATUS_NUMERICAL_FAILURE`.
   The output remains positive zero on every unsuccessful return.

The pre-subtraction guards avoid the unnecessary FE_OVERFLOW sticky flag
previously observed for extremely wide **finite** input data. The guards
are conservative and can select a safe alternative near the boundary even
when the ordinary subtraction would round to a finite value. This does not
qualify every floating-point environment: other exception flags, underflow,
trapping modes, alternate rounding modes, and fast-math builds remain outside
the Drag-1b1 qualification scope. Results may differ in final bits among
architectures and compiler FP settings.

Scientific and performance qualification needs separate independent high-
precision reference values and ULP/error-budget analysis. A successful unit
test is not proof that the choice of interpolation is physically accurate.

### Deterministic failure ordering

1. `BBTC_STATUS_INVALID_ARGUMENT`: null output, null nodes, count < 2, or
   count exceeding `PTRDIFF_MAX / sizeof(node)`. No attempt is made to detect
   fabricated pointers, insufficient backing allocations, or aliasing.
2. `BBTC_STATUS_NAN_INPUT`: NaN query or any NaN in the supplied nodes.
3. `BBTC_STATUS_NONFINITE_INPUT`: infinity in query or any node.
4. `BBTC_STATUS_INCONSISTENT_CONFIGURATION`: duplicated/decreasing x nodes.
5. `BBTC_STATUS_OUTSIDE_DOMAIN`: finite query outside the closed x interval.
6. `BBTC_STATUS_NUMERICAL_FAILURE`: nonfinite interpolation arithmetic.

No new status codes are introduced. If `out_y` is nonnull, it is initialized to
positive zero before input validation and is left at positive zero on any
failure; when the caller passes a null output the function cannot write to it.
The caller must ensure `out_y` does not overlap any input node.

## Regression coverage

`tests/test_numeric_linear_table.c` tests all three families for exact knots,
multiple segment slopes, signed ordinate zero, interpolation of signed values,
upper/lower domain rejection, null/count/extent rejection, duplicate and
inverted x, NaN versus infinity ordering, output-zero transactionality,
immutable input, overflowing intermediate x span and y difference, and closely
spaced machine-representable knots. Wide-span cases additionally assert
no FE_OVERFLOW sticky flag when the platform exposes and can clear it.

`tests/test_numeric_linear_table_cpp.cpp` is a C++11 consumer: verifies the
function pointer signature and links an actual C implementation. It is
conditioned on an available C++ compiler; BBTC's production library stays C23.

Both are ordinary CTest entries. This milestone adds no runtime dependency on
Python or JBM servers. Python remains optional in Drag-1b0 test configuration.

**Acceptance:** GCC and Clang Debug/Release full suite, checks for a clean
Git diff, optional sanitizers if supported, and independent inspection of
validation precedence and C++ header ABI. The current tools do not test all
CPU floating-point environments or guarantee bit-identical cross-platform
results. Add those measurements to a later numerical qualification record.

## Explicitly deferred

- Importing or redistributing upstream tables; obtaining redistribution rights.
- Certified dataset precision, original measurement/area assumptions and
  numerical interpolation oracle comparison.
- Drag model selection, ballistic coefficient handling, retardation equations,
  force/moment provider binding, terminal ballistics or firing solutions.
- Enabling any catalog entry or changing `qualification`/`built_in_available`.
- Rehabilitating GL's original physical normalization and velocity convention.

**Exit gate:** only the generic linear interpolation infrastructure may be
accepted. Historic data remain unqualified and unavailable to production.
