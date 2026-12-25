# Drag-1b2a — Independent native-precision interpolation accuracy characterization

**Status:** experimental numerical verification tooling; **not** scientific drag-model qualification.
**Base checkpoint:** `53e9bc3` (`feature/eb_drag_models_1b`, Drag-1b1).
**Production code impact:** none. No change to `bbtc::bbtc`, its status codes, or built-in reference-model availability.

## Purpose and separation of concerns

Drag-1b1 added three C23 entry points for a checked, unit-agnostic numerical
linear-table evaluator. Existing C/C++ contract tests verify pointers, NaN and
infinity precedence, domain rejection, exact nodes, and native storage. They do
not independently measure rounding error against the *mathematically exact*
linear interpolant. Drag-1b2a creates the first reproducible characterization
of that error; it **does not** claim complete numerical qualification.

All measurements use **manufactured, physically meaningless two-node tables**.
No historical G1/G7/GL, ballistic coefficients, projectiles, aerodynamic forces,
or atmospheric assumptions enter this test. This deliberate separation allows
us to find numerical weaknesses before selecting a physical model.

## Independent architecture

Two tools and one self-test suite are introduced:

- `tools/drag/linear_table_oracle_driver.c`: small C23 measurement bridge.
  Linked against the actual `bbtc::bbtc` library, it parses `float`, `double`,
  and `long double` request values *independently* using `strtof`, `strtod`,
  and `strtold`; reports each ABI's `FLT_RADIX`, `*_MANT_DIG`, `*_MIN_EXP`,
  `*_MAX_EXP`; calls the public BBTC evaluator; prints the **native** rounded
  operand and result values with C hexadecimal `%a`/`%La`.
- `tools/drag/qualify_linear_table.py`: Python standard-library-only oracle.
  Converts the native hexadecimal strings exactly into `fractions.Fraction`;
  computes the line independently; measures error; emits per-family summaries,
  worst sample evidence, and failure records in JSON. **No conversion through
  Python `float` occurs, including for x87 extended `long double`.**
- `tests/test_numeric_linear_oracle.py`: self-tests for exact parsing, powers
  of two, ULP definitions, rational cancellation, format range, and deterministic
  seeded test generation. These do not substitute for the linked C bridge.

This is a *black-box* check of the public `bbtc_numeric_linear_table_evaluate_*`
APIs. It does not import or duplicate the C source algorithm or adapt its
arithmetic decisions into the expected value.

### Exact mathematical oracle

For a valid, interior query `x` and strictly increasing endpoints:

\[
Y_{exact}=y_0+\frac{(y_1-y_0)(x-x_0)}{x_1-x_0}.
\]

All four coordinates and the query are interpreted as the **actually rounded
native binary inputs** reported by the driver, not as decimal strings or their
original unrounded source expressions. Every operation in this oracle uses
arbitrary-precision integers/rationals; it has no binary-floating-point
intermediate rounding or implementation-dependent extended registers.

The C driver also reports the actual native output. A mismatch of the fixed
request/reply protocol, a missing family, an invalid test interval, nonzero
status, or nonzero exit from the driver fails the test. The tool records a
limited set of reproducible errors rather than silently dropping samples.

### Measurement definitions

Let `y_hat` be the exact Fraction represented by BBTC's native result.
Absolute error is `E_abs = |y_hat - Y_exact|`. Relative error for a nonzero
reference is `E_rel = E_abs / |Y_exact|`; **relative error is not meaningful at
an exact zero** and is reported as zero there only for summary compatibility.
The worst-case report includes absolute error separately.

For radix-two precision `p`, `emin`/`*_MIN_EXP` from `<float.h>`, and an exact
nonzero reference `Y_exact`, define its reference-scaled ULP as:

\[
ULP(Y)=2^{\max(\lfloor\log_2|Y|\rfloor-p+1,\;emin-p)}.
\]

At zero, use the minimum subnormal spacing `2**(emin-p)`. Then report
`E_ulp = E_abs / ULP(Y_exact)` as an **unrounded rational ratio**, displayed
as a compact decimal only when writing human-readable JSON. This is not the
adjacent-representable-value distance at the computed output and it does not
claim correctly rounded results. ULP error may be very large under near-zero
cancellation while endpoint-scale absolute error remains small; investigate
both.

### Preliminary *sanity* criterion (not an error bound guarantee)

All test cases must return `BBTC_STATUS_SUCCESS` and satisfy:

\[
E_{abs}\le32\times2^{1-p}\times\max(1,|y_0|,|y_1|).
\]

This deliberately loose **endpoint-scale** envelope is a guard against
catastrophic errors, not a theorem, a claimed universal error bound, or a
maximum-ULP specification. Unlike ULP-at-the-exact-result, it remains useful
when a line crosses zero. A PASS therefore qualifies the test **harness and
sampled behavior under this limited policy**, *not* the scientific accuracy of
all possible inputs. Further rounds should establish principled tighter bounds
and correct any weaknesses first.

## Test corpus

The deterministic corpus contains nine fixed probes per scalar family plus a
configurable number of seeded randomized interior queries. Fixed probes cover:
ordinary and opposite-slope interpolation, exact midpoint, equal/opposite
finite near-maximum x and y endpoints, reversed wide y endpoints, and
cancellation. Random nodes use small integer significands times exact powers
of two, with independently selected x/y exponents spanning central,
subnormal, and large-normal scales when representable in the chosen C format.
The driver prints each actual native parsed value; Python never silently
assumes the input conversion succeeded exactly.

The RNG is `random.Random(seed ^ family_salt)`; the recorded integer seed,
per-family requested case count, format metadata, complete worst-ULP native
request and response, and first twelve failures are sufficient to reproduce a
reported anomaly in the same program/compiler/platform environment.

This initial corpus **does not** exhaust the full input domain, rounding modes,
all branching paths, FE exception flags, or table lengths beyond two. The
Drag-1b1 C tests remain responsible for structural validation and exact-node
behavior. Future tests should add adversarial neighboring-representable knots,
rounding-mode qualification, metamorphic checks, and more difficult signed-zero
and subnormal cases. Never infer universal accuracy from one random seed.

## Build, run, and inspect

The C driver and Python oracle tests are registered with CTest **only when
Python 3.9+ is available**, in keeping with Drag-1b0's compiler-only support.
No Python dependency enters the BBTC production library. A configured build
with Python gains **two CTest tests**:

1. `bbtc.numeric_linear_oracle_selftest` — nine Python oracle unit tests.
2. `bbtc.numeric_linear_oracle` — compiled linked C bridge and 256 seeded
   random samples plus fixed probes per scalar family.

The default number of CTest test cases therefore rises from 60 to **62**.
Every build directory holds its own report:
`<build-dir>/tests/drag_1b2a_oracle_report.json`.

Example from the existing `BBTC_VVUQ_B2b` worktree:

```bash
(
    set -e
    cd "$HOME/Projects/BBTC_VVUQ_B2b"
    cmake -S . -B /tmp/bbtc-drag1b2a-gcc-debug \
        -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ \
        -DCMAKE_BUILD_TYPE=Debug -DBBTC_BUILD_TESTS=ON
    cmake --build /tmp/bbtc-drag1b2a-gcc-debug -j"$(nproc)"
    ctest --test-dir /tmp/bbtc-drag1b2a-gcc-debug --output-on-failure
)
```

For larger offline characterization, reuse the compiled driver and generate
an independent report with the pinned seed:

```bash
python3 tools/drag/qualify_linear_table.py \
    --driver /tmp/bbtc-drag1b2a-gcc-debug/tests/bbtc_linear_table_oracle_driver \
    --cases 4096 --seed 0xB16B2 \
    --report "$HOME/BBTC_Research/Drag_1b/drag_1b2a_gcc_debug.json"
```

Review `families.f.worst_ulp_case`, `.d`, `.l`, the raw native hexadecimal
values, and the other two reported peak metrics. If changing compilers,
optimization levels, processor ABI, or `long double` representation, retain
separate reports. The tool requires binary floating formats and refuses to
invent ULP semantics on nonbinary platforms.

## Interpreting results responsibly

During local isolated verification on a Linux x86-64 test host with GCC and
Clang, a 256-random-case run yielded **worst sampled reference-scaled ULP errors
above 100** on individual families, despite no violations of the broad scale
sanity envelope. These are *findings* worth investigating, not an acceptance
of 100+ ULP as an appropriate numerical target. They often occurred near
cancellation or challenging coordinate scales. Reproduce on the developer's
actual compiler/ABI and inspect the raw cases before attributing causality.

Do not label this milestone "correctly rounded" or "accuracy certified." Our
next analysis should seek the causes of high-ULP cases and determine whether
alternative formulations or higher-precision intermediates can improve them
without sacrificing native precision, determinism, or the published error
contracts. The optimization and trusted-table fast path remain out of scope.

## Release gate and physical limitations

Drag-1b2a does not touch reference-drag model metadata, table licensing,
ballistic-coefficient conventions, Cd normalization, historical GL G-functions,
or trajectory integration. G1/G2/G5/G6/G7/G8/GI/GS/RA4 remain unqualified
candidate source sequences; GL remains blocked pending an independently
qualified historical velocity-indexed implementation. All three scalar
families retain their original public Drag-1b1 contracts.
