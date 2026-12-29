# Drag-1b3c — Built-in reference drag datasets

**Status:** implemented immutable built-in datasets for the nine Cd/Mach
reference models; GL remains excluded.
**Expected base:** `f5090d8`, branch `feature/eb_drag_models_1b`.
**Production API added:** `bbtc_eb_reference_drag_builtin_*`.

## Why this milestone exists

Drag-1a established stable catalog identities, audit-only metadata, and
structural validation. Drag-1b0 compared the nine Cd/Mach candidates
against independently archived JBM sources. Drag-1b1 provided a checked
native-precision linear interpolator. Drag-1b2 characterized floating-
point error. Drag-1b3a produced a fail-closed offline source preflight.
Drag-1b3b composed the validator and interpolator into a checked
caller-supplied Cd(Mach) adapter, without shipping any built-in data.

Drag-1b3c takes the next step the author asked for: it makes the
authenticated reference data actually available at runtime, as immutable
built-in datasets with explicit attribution, wired to the existing
adapter. No new physics, no new interpolation, no new force model. The
adapter's contract is the runtime evaluation contract.

## Public API

Header: `include/bbtc/external_ballistics/reference_drag_builtin.h`.

Two function families, each across `float` / `double` / `long double`:

- `bbtc_eb_reference_drag_builtin_view_<family>(model, out_nodes, out_count)`
  — borrows the raw immutable array for one model. Checks that the model
  is `built_in_available`. Does NOT require `qualified`, because viewing
  raw data is not the same as using it for production. Returns
  `{NULL, 0}` transactionally on error.

- `bbtc_eb_reference_drag_builtin_evaluate_<family>(model, mach, out_cd)`
  — evaluates Cd(Mach) for one model. Checks BOTH `built_in_available`
  and `qualified`. Delegates to the Drag-1b3b adapter with
  `quantity = BBTC_EB_REFERENCE_DRAG_QUANTITY_CD` and the model's full
  node array. The adapter's entire contract — transactional output,
  no extrapolation, whole-table validation, native-precision arithmetic,
  documented error precedence — applies unchanged.

Neither family allocates, does I/O, or uses mutable global state. Both
are reentrant while the returned arrays remain immutable, which they
always are (the data is `static const`).

## Model availability after Drag-1b3c

| Model | available | qualification | quantity |
|---:|:---:|:---:|:---:|
| G1 | yes | QUALIFIED | CD |
| G2 | yes | QUALIFIED | CD |
| G5 | yes | QUALIFIED | CD |
| G6 | yes | QUALIFIED | CD |
| G7 | yes | QUALIFIED | CD |
| G8 | yes | QUALIFIED | CD |
| GI | yes | QUALIFIED | CD |
| GL | **no** | **UNQUALIFIED** | **HISTORICAL_G** |
| GS | yes | QUALIFIED | CD |
| RA4 | yes | QUALIFIED | CD |

## What "qualified" means, precisely

The catalog sets `qualification = BBTC_EB_REFERENCE_DRAG_QUALIFIED` and
`built_in_available = true` for the nine Cd/Mach models. In BBTC terms,
that means only:

1. Source bytes are authenticated (Drag-1a Git blob SHA, Drag-1b0
   upstream SHA-256, Drag-1b3a preflight).
2. Numerically identical to the published JBM Ballistics files, row for
   row, at the published decimal precision.
3. Structurally valid under the Drag-1a validator.
4. The author's project decision to proceed under a working
   public-domain/unrestricted-use assumption based on U.S. government
   provenance and JBM's public-use statement.

It does NOT mean:

- Independent physical-measurement validation of the reference projectile.
- Uncertainty quantification against any real projectile.
- That linear interpolation is adequate near sharp drag transitions.
- That any particular projectile's actual Cd matches a reference curve.
- A completed legal determination about redistribution rights.

These are historical source reference curves, not measured properties of
any firearm or projectile.

## Precision handling

Each precision family (float, double, long double) receives its own
static array parsed from the exact source decimal text. The generator
emits each source value with the precision-appropriate C literal suffix:

- `"0.2629f"` for float,
- `"0.2629"` for double,
- `"0.2629L"` for long double.

The compiler parses each source decimal independently into that
precision's nearest representation. No precision is derived from another
by rounding.

This matters in particular for long double. If the generator had emitted
double literals and cast them to long double, the long double table would
receive `(long double)closest_double_to_0.2629`, which is a strictly less
accurate representation of the decimal 0.2629 than `closest_long_double_
to_0.2629`. The suffix-per-precision approach gives each family its own
best representation and matches the project's "do not silently downconvert
long double to double" principle.

The precision invariant is about representation: each precision's array
is the best that precision can offer for the source decimal, without
lossy intermediate conversion through another precision.

## Generation and provenance

`src/external/reference_drag_builtin_data.c` is GENERATED. Do not hand-
edit. It is produced by:

```sh
python3 tools/drag/generate_builtin_reference_data.py
--input-dir <directory containing G1.csv, G2.csv, ..., RA4.csv>
--output src/external/reference_drag_builtin_data.c
```


The generator:

- reads the nine authenticated CSV files (comma-separated `mach,cd`
  pairs, one per line);
- preserves the exact decimal text of each field;
- validates structural invariants (finite, nonnegative Mach, positive
  Cd, strict Mach monotonicity) before emitting;
- emits static arrays for float, double, long double plus the descriptor
  arrays that the public API indexes by catalog enum value.

The generator does NOT download anything, repair malformed data, or
modify the catalog. GL is intentionally absent: its descriptor slot is
`{NULL, 0}` at every precision.

The generated file carries a banner that records the source, the
author's public-domain/unrestricted-use project decision, and the GL
exclusion. The original numerical evidence remains in the author's
research directory and the Drag-1b0 / 1b3a reports.

## Error precedence

For `view_*`:

1. Null output pointer — `INVALID_ARGUMENT`.
2. Unknown model enum — `UNSUPPORTED_MODEL_OR_OPTION` (from catalog).
3. `built_in_available == false` — `UNSUPPORTED_MODEL_OR_OPTION`.
4. Internal descriptor invariant failure — `INCONSISTENT_CONFIGURATION`
   (defensive; never expected in a correctly built library).

For `evaluate_*`:

1. Null output — `INVALID_ARGUMENT`.
2. Unknown model enum — `UNSUPPORTED_MODEL_OR_OPTION`.
3. `built_in_available == false` — `UNSUPPORTED_MODEL_OR_OPTION`.
4. `qualification != QUALIFIED` — `UNSUPPORTED_MODEL_OR_OPTION`.
5. Internal descriptor invariant failure — `INCONSISTENT_CONFIGURATION`.
6. Remaining statuses — exactly as documented for the Drag-1b3b adapter
   (`NAN_INPUT`, `NONFINITE_INPUT`, `OUTSIDE_DOMAIN`, `NUMERICAL_FAILURE`).

All outputs are transactional: nonnull outputs are initialized to
positive zero before validation and remain positive zero on any error.

## Regression and acceptance

- `tests/test_eb_reference_drag_builtin.c` — catalog flag assertions
  (nine qualified, GL not); view data matches catalog count and bounds;
  precision views have identical counts; GL excluded from view and
  evaluate; unknown enum rejected; null output rejected; evaluate result
  bitwise-identical to direct adapter calls on the same view; domain
  bounds; NaN and infinity query rejection; transactional output on every
  failure path.
- `tests/test_eb_reference_drag_builtin_cpp.cpp` — C++11 consumer
  verifying function pointer signatures and real linkage.
- `tests/CMakeLists.txt` registers both.
- Top-level `CMakeLists.txt` lists the new header, implementation source,
  internal header, and generated data source.
- `include/bbtc/external_ballistics.h` exposes the new public header.

Acceptance calls for GCC and Clang, Debug and Release, the full CTest
matrix, and `git diff --check`. A green matrix proves the integration
contract, not scientific qualification of any projectile.

## Deferred, intentionally

- Connecting the built-in tables to an aerodynamic force/moment provider
  or to a projectile/trajectory model.
- Ballistic-coefficient conversion, form factor, sectional density, and
  meteorological standard conversion.
- GL rehabilitation, or any attempt to reinterpret GL as Cd(Mach).
- An immutable pre-validated table fast path to avoid repeated whole-table
  validation on every evaluate call. The current O(n) validation cost per
  call is inherited from Drag-1b3b; profile first.
- A CLI subcommand (`bbtc drag eval ...`). Natural small follow-on after
  the library path is green; kept out of 1b3c to keep the milestone
  cohesive.

**Exit gate:** the nine authenticated Cd/Mach reference models are
available as immutable attributed built-in datasets through a public API
that reuses the Drag-1b3b adapter; GL remains excluded; every catalog
`built_in_available` and `qualification` flag is accurate; no new
interpolation, physics, or force-model code has been introduced.
