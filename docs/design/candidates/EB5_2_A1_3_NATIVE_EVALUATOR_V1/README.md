# EB5.2 A1.3 — Native C23 Lower-Atmosphere Evaluator Candidate V1

**UNACCEPTED RESEARCH; NOT A BBTC PUBLIC API OR PRODUCTION IMPLEMENTATION.**

This package is an original, stand-alone C23 experiment that evaluates the
**dry U.S. Standard Atmosphere, 1976, lower-region reference** for geometric
altitudes **0–86,000 m inclusive**. It demonstrates actual native arithmetic,
not just native input generation. It does **not** attempt to implement the
thermosphere, exosphere, wind, humidity, real-world weather, or rarefied-flow
physics. The sampled sound speed is the USSA76 **formal** acoustic coefficient;
near the upper boundary it is not evidence that continuum acoustics is valid.

BBTC is released under the **custom BBTC Source-Available License v1.0**. The
stand-alone experiment is intended to reside in that repository alongside
unaccepted scientific design materials; its inclusion is not consent to
incorporate third-party code, coefficients, or datasets with separate licenses.
The atmospheric constants and formulae are transcribed from scientific
references, not a third-party reference implementation's copyrighted source.

## Scientific reference and pre-existing independent evidence

- *U.S. Standard Atmosphere, 1976*; NASA-TM-X-74335 / NOAA-S/T-76-1562.
- USSA76 lower-region equations: geometric/geopotential (18–19), hydrostatic
  pressure profiles (33a/b), lower density (42), formal sound speed (50),
  and numerical constants and layers (Tables 2 and 4).
- Source Table 8: **geometric** 80–86 km molecular-mass ratio knots.
  **Piecewise linear interpolation** between these knots is **BBTC's proposed
  numerical convention**, not a method claimed to be uniquely specified in
  the original publication.
- `../EB5_2_A1_ORACLE_V1/generate_oracle.py` is the independent 70-digit
  Decimal scientific reference. This experiment must not import it into the C
  functions or derive expected outputs from itself.
- `../EB5_2_A1_NATIVE_PRECISION_V1/native_reference.csv` contains **414
  native input vectors**, 404 supported and 10 outside the domain, with
  independent Decimal expectations at **the exact native binary inputs**.
- `../EB5_2_A1_3_ROUNDING_FLOOR_V1` records the unavoidable representation
  error. Do not confuse its half-ULP floor with this experiment's numerical
  algorithm and libm error.

## Files

| File | Purpose |
|---|---|
| `evaluator.h` | Experimental status, state records, and heavily documented C23 declarations. |
| `evaluator_float.c` | Explicit native-float implementation using `expf`, `log1pf`, `sqrtf`. |
| `evaluator_double.c` | Explicit native-double implementation using `exp`, `log1p`, `sqrt`. |
| `evaluator_long_double.c` | Explicit native-long-double implementation using `expl`, `log1pl`, `sqrtl`. |
| `evaluator_driver.c` | Batch exact-input hex protocol; status and output-zeroing self-tests. |
| `run_evaluation.py` | Strict GCC/Clang compile, experimental execution, Decimal comparison and reporting. |
| `REVIEW_NOTES.md` | Scientific, numerical, performance and acceptance limitations. |
| `SHA256SUMS` | Static source-file integrity checks (excludes generated results). |

## Invocation, from this directory

The scripts require Python 3.10+, GCC and Clang with C23 mode, a C math library,
and the **existing research directories as siblings**. There are no external
Python packages, network requests, downloads, persistent executables, or
other BBTC source/build modifications.

```sh
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 run_evaluation.py --write
PYTHONDONTWRITEBYTECODE=1 python3 run_evaluation.py --verify
```

- `--write` refuses to overwrite `numerical_report.csv`.
- `--verify` recompiles and reevaluates all profiles, checking that the report
  matches exactly **on the same toolchain/ABI/math-library setup**.
- C candidates are compiled at `-O0` and `-O2` with `-Wall -Wextra -Wpedantic
  -Werror`, `-fno-fast-math`, `-ffp-contract=off`, and `-std=c23`.
- The compiled program checks nearest-even runtime rounding and reports
  `FLT_RADIX`, significand bits, and storage bytes, which must match the
  machine that generated `native_reference.csv`. It does not assume that
  `long double` is IEEE binary128; on x86-64 it may be 80-bit extended precision
  padded to 16 bytes.
- `--selftest` checks null-pointer behavior, nonfinite/domain diagnostics,
  inclusive endpoints, neighbor rejection, and zero output on failure.
- The Python harness checks all **414 requested statuses**, all unsupported
  outputs are zero, and compares four scientific quantities for each of the
  **404 supported** native inputs. It generates **48 summary rows** for two
  compilers × two optimizations × three families × four physical quantities.

## Numerical interpretation

- Reported **ULP error** = `abs(native - Decimal ideal) / output ULP`. This
  **includes** the unavoidable output-rounding component. ULP spacing is
  calculated from the native output's hexadecimal value and native precision.
- Reported **relative** and **absolute** errors are separate metrics.
- A deliberately loose `0.1%` relative-error gross-discrepancy alarm helps
  detect catastrophic mistakes; it is **NOT** a BBTC acceptance tolerance.
- The generated report is platform-specific. It should be reviewed, not
  committed as canonical cross-platform numerical output without metadata.
- No ULP ceiling for production has been approved. Differences between
  compilers, C libraries, rounding modes and `long double` ABIs require
  independent review.

## Next review

1. Review worst-case pressure and density ULP errors (notably accumulated
   hydrostatic layer-base error), compare to the representation floor.
2. Audit 80–86 km ratio interpolation, layer handoff, boundary-neighbor cases
   and scientific validity separately from numerical accuracy.
3. Consider independent improvements to native pressure calculation, measure
   benchmark timing, and test sanitizers and further compilers/platforms.
4. Propose family/quantity-specific **accepted** tolerances only after
   evaluating several correct algorithms and cross-platform results.
5. Only after contract acceptance should the model move into production
   `src/external/` with public `include/bbtc/` interfaces.
