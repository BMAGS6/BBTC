# EB5.2 A1.2 — native floating-point boundary characterization V1

**Status: independent preimplementation verification evidence, not accepted
contract material.** Prepared 2026-12-16, based on the sealed EB5.1 commit
`35067532c3382dd7899c843a9a6d35c9a0a24509`.

## Why this exists

The existing `EB5_2_A1_ORACLE_V1` calculates 46 atmospheric reference states
using Python Decimal, but does not test the immediately adjacent **native C**
representable inputs. A one-micrometre bracket is not a `nextafterf`,
`nextafter`, or `nextafterl` bracket. This package characterizes all three C
families and generates prospective independent exact-input test vectors.

**It does not implement or test BBTC production atmospheric equations.**
The C component generates **inputs only**; the already-reviewed, checksum-
verified A1 Decimal oracle generates reference thermodynamic results at the
**exact binary value** of each native input. None of this freezes a C numerical
error tolerance or guarantees a particular `long double` representation.

## Prerequisites

- Put this folder in `docs/design/candidates/` as a sibling of the already
  installed `EB5_2_A1_ORACLE_V1/` directory.
- Python 3.11+ standard library (no packages), and a C compiler supporting
  `-std=c23`, plus its math library. Default compiler: `cc`.
- Everything operates locally. No package downloads, sockets, network calls,
  BBTC includes, CoH includes, compiler-specific `long double` assumptions,
  or external physics libraries.

## Run safely

```bash
cd docs/design/candidates/EB5_2_A1_NATIVE_PRECISION_V1
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 run_native_precision.py --write
PYTHONDONTWRITEBYTECODE=1 python3 run_native_precision.py --verify
```

The first run creates two **platform-specific untracked output files**:

1. `precision_profile.csv`: current compiler/ABI radix, mantissa digits,
   decimal round-trip digits, exponent limits, and storage bytes for each
   family. A larger storage size by itself does not prove higher precision.
2. `native_reference.csv`: 414 native positions (`46 cases x 3 families x
   [below, at, above]`). Every position includes its canonical exact C
   hexadecimal literal. For supported 0–86,000 m positions the reference
   properties are calculated with the existing high-precision Decimal oracle;
   out-of-range neighbors are explicitly labeled `outside_domain` and
   receive no fabricated physical output.

The `--verify` pass recompiles the C harness and reproduces both files
byte-for-byte under the same compiler/ABI. Do not delete or overwrite outputs
when comparing results; on failure share the actual diagnostic output.

To run a different C compiler, specify `--compiler clang` or `--compiler gcc`
with corresponding **separate evidence directories**—do not overwrite one
compiler's results with another's. The tool intentionally rejects overwrites.

## Scientific definition

Inputs are the original 46 source/derived geometric altitudes of the A1 oracle.
They are parsed separately into native float, double, and long double using
`strtof`, `strtod`, and `strtold`. Adjacent values are generated separately with
`nextafterf`, `nextafter`, and `nextafterl`. The exact C `%a`/`%La` outputs
are decoded as powers of two by Python Decimal, without converting through
Python binary64. This is important on platforms with extended or quad
`long double`.

For a supported exact binary altitude, the CSV reference calculations reuse
USSA76 lower-atmosphere equations and the provisional geometric-knot linear
interpolation *from the existing A1 oracle*. The output includes kinetic
thermodynamic temperature, molecular-scale temperature, static pressure,
density, and a **formal** acoustic coefficient. The outputs are **ideal
mathematical evaluations at rounded native inputs**, not simulations of C
floating-point rounding within every mathematical operation. They are
not physical weather measurements or proof of continuum-acoustic validity
at 86 km.

## Limitations and next acceptance tasks

- `native_reference.csv` values cannot become C production test expected
  values until source provenance, native rounding-error budgets, interpolation
  policy, and scientifically meaningful test tolerances have been reviewed.
- At and around 86 km the upper model defines an independently rounded
  boundary state; this package only evaluates the lower model in-domain.
- Current C standard library behavior, rounding mode, compiler flags, and
  target ABI matter. The ordinary default C rounding environment is used;
  disable fast-math in any later production comparison.
- A failing package or a surprising `long double` profile is a diagnostic
  finding, not permission to change the sealed EB5.1 API.
- BBTC remains under its **custom BBTC Source-Available License v1.0**.
  The package is independently written and incorporates no third-party
  scientific source code or model datasets.
