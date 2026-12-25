# Drag-1b2b0 — Exact-oracle error triage and cancellation evidence

**State:** development-only diagnostic enhancement; not a change to BBTC's
production interpolator or to the scientific release status of any drag model.
**Baseline:** `6794312`, feature/eb_drag_models_1b.
**Purpose:** retain reproducible evidence when relative error, absolute error,
and reference-scaled ULP error tell very different stories.

## Why the additional measurements matter

Drag-1b2a's exact-Fraction oracle found that a loose endpoint-scaled sanity
bound can pass even while the computed value differs substantially from a
*small nonzero* exact result in relative terms. This behavior is typical of
cancellation-sensitive arithmetic: the output can be tiny compared with the
positive and negative contributions from which it is assembled. Whether the
conditioning or the arithmetic algorithm dominates a given failure **must be
investigated**, not assumed from an aggregate error score.

The historical drag source files and physical drag conventions have no part in
this test. The synthetic two-node line is a general-purpose mathematical
object; it is neither a firing solution nor a physical ballistics calculation.

## Exact mathematical definitions

For finite native inputs `x0 < x1`, `x0 <= x <= x1` and exact rational
interpretion of their hexadecimal representations, define

    w = (x - x0) / (x1 - x0)
    A = (1 - w) * y0
    B = w * y1
    Y = A + B

All of these quantities are Python `fractions.Fraction` values. The oracle
calculates `Y` independently of BBTC's C implementation.

- **Absolute error:** `|Y_native - Y|`, meaningful even when `Y = 0`.
- **Relative error:** `|Y_native - Y| / |Y|` only when `Y != 0`.
- **Reference-scaled ULP error:** absolute error divided by the binary ULP
  spacing at the **exact reference's magnitude**, with subnormal handling as
  documented in Drag-1b2a.
- **Ordinate-contribution cancellation indicator:**

      K_y = (|A| + |B|) / |Y|,  for Y != 0.

  It measures cancellation between the two *exact* weighted ordinate
  contributions. It is at least 1 for a nonzero result. A large value means
  that `Y` is very small compared with its terms. It is **not the complete
  interpolation condition number**: it does not include how changes to
  `x0`, `x1`, and `x` affect the answer, nor prove an observed error is
  unavoidable. Never use `K_y` to justify accepting a large error by itself.

When `Y == 0`, relative error and `K_y` are undefined. Instead of reporting
`relative_error = 0` as if it meant perfect accuracy, Drag-1b2b0 retains
`zero_reference_nonzero_error_count` and the first offending native input and
output. The older summary `max_relative_error_for_nonzero_reference` remains
backward compatible and continues to exclude exact-zero references.

## Report schema additions (per floating-point family)

All Drag-1b2a fields remain available, including its preliminary *scale*
acceptance criterion. Top-level `report_schema_version = 2` and
`analysis_extension` distinguish these reports from Drag-1b2a's original
schema without changing the baseline milestone identity. New per-family fields:

- `worst_relative_case`: index, original deterministic request, six native
  hex input/output strings, exact mathematical reference, absolute/relative
  and ULP errors, and exact-`Fraction` cancellation indicator printed in
  scientific notation.
- `zero_reference_nonzero_error_count`: number of cases whose exact line is
  zero but the measured C result is nonzero.
- `first_zero_reference_nonzero_error`: reproducible input/output from the
  first such case, otherwise null.

Like Drag-1b2a, decimal summaries are formatted for human readability; exact
fractions remain inside the oracle computation. The `native_inputs_and_output_hex`
field is the authoritative evidence for exact replay, not the rounded scientific
summary strings.

## Execution and interpretation

Run from the BBTC worktree, preserving one report per compiler/build type.
Unlike a shell block using `set -e`, the sample below deliberately records a
nonzero oracle return rather than silently skipping the remaining builds:

```bash
(
    set -e
    cd "$HOME/Projects/BBTC_VVUQ_B2b"
    root="$HOME/BBTC_Research/Drag_1b/Drag_1b2b0"
    mkdir -p "$root"
    failures=0
    for cc in gcc clang; do
        for mode in Debug Release; do
            build="/tmp/bbtc-drag1b2a-${cc}-${mode}"
            echo "=== $cc $mode ==="
            if python3 tools/drag/qualify_linear_table.py \
                --driver "$build/tests/bbtc_linear_table_oracle_driver" \
                --cases 4096 --seed 0xB16B2 \
                --report "$root/${cc}_${mode}_4096.json" \
                > "$root/${cc}_${mode}_4096.log" 2>&1; then
                result=0
            else
                result=$?
                failures=$((failures + 1))
            fi
            echo "oracle exit code: $result"
            tail -n 5 "$root/${cc}_${mode}_4096.log"
        done
    done
    test "$failures" -eq 0
)
```

**Caution:** this is diagnostic guidance; a nonzero status must not be hidden
as a successful qualification. If any report does not exist, inspect its log
and re-run the corresponding command interactively.

### Interpreting a passing run

A PASS proves only that the sampled cases satisfy Drag-1b2a's **preliminary
endpoint-scaled sanity envelope**. It is not proof of a small worst-relative
or worst-ULP error, correct rounding, or scientific release readiness.

Use the new `worst_relative_case` to identify what actual inputs produced the
worst sampled relative error. Reproduce the native inputs with the bridge, and
compare the binary output to the exact rational result. For each hard case,
record whether the abscissa fraction `w` lost precision, cancellation occurred
in the ordinate arithmetic, or a near-subnormal result changed the ULP scale.

### Next experiment, not yet part of this patch

Introduce candidate **numerical methods** in a separate developer-only tool:
ordinary `fma(w, y1-y0, y0)`, convex endpoint blending, and carefully analyzed
scaled/compensated formulas. Measure each candidate against the *same exact
native inputs* with a shared oracle. Do not replace the production kernel
until the numerical improvement, fenv behavior, costs, and cross-compiler
regression results are defensible.

## Scope and fail-closed policy

This patch changes only Python characterization code, its unit tests and this
design document. It does not modify `src/numerics/linear_table.c`, the public
API, status precedence, historical data, compiled-in drag models, or trajectory
integration. No drag model is scientifically qualified by these measurements.
