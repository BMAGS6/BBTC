# EB5.2 A1.3 — Native C23 Pressure-Algorithm Comparison V2

> **UNACCEPTED SCIENTIFIC RESEARCH — NOT A PRODUCTION BBTC API.**
> V1 remains the committed numerical baseline. No new pressure algorithm or
> error tolerance is accepted by installing or testing this experiment.

This package preserves two original and independently compilable **native C23**
implementations of the dry *U.S. Standard Atmosphere, 1976* lower reference
(geometric height **0–86,000 m inclusive**). Both calculate the same four
outputs with `float`, `double`, and `long double`; they differ in **how the
hydrostatic base pressure is obtained**. The geometric/geopotential conversion,
source layer table, 80–86 km molecular-mass interpolation proposal,
thermodynamic closure, native precision, return statuses, output-zeroing
behavior, and text protocol remain the V1 research contract.

User-approved formatting conventions are deliberately retained:
C23 apostrophe digit separators, explicit native literal suffixes, macros
for scientific constants, and unbraced single-statement `if`/`else` clauses.
Every numerical function has a detailed Doxygen/source-physics description.

## Research variants (not yet accepted)

1. **`log_ratio`** sums each layer's dimensionless logarithmic pressure ratio
   and calls the corresponding native `exp*()` **once**. Its defining expression
   is `p = p0 * exp(sum_i(ln(p_i+1 / p_i)))`. It avoids intermediate rounded
   pressure products but incurs finite-precision summation and transcendental
   rounding errors. This alternative **did not improve** the original 414-vector
   accuracy measurement on our reference machine.
2. **`boundary_bases`** stores the seven base temperatures and pressures as
   immutable, high-precision **derived** decimal literals, rounded by the
   compiler into each native type. It evaluates only the final layer's local
   pressure continuation. Base values come from 70-digit Decimal evaluation of
   the USSA76 nominal equations, **not** from copied third-party source code
   or falsely precise published observations. An independent script checks
   that all 42 literals still match the existing A1 scientific oracle.

**Notable caution:** the boundary-base experiment has slightly worse maximum
`long double` ULP accuracy than V1 in the original dataset. Neither experiment
should replace V1 automatically; measured improvements may not generalize.

## Scientific basis

- Original *U.S. Standard Atmosphere, 1976*; NASA-TM-X-74335 / NOAA-S/T-76-1562,
  Part 1, Eqs. 18, 33a/b, 42, 50 and Tables 2, 4, 8.
- Existing `../EB5_2_A1_ORACLE_V1/generate_oracle.py` defines the independent
  nominal-constant scientific reference; `_layer_bases()` is evaluated under
  an explicitly set 70-digit Decimal context.
- Existing `../EB5_2_A1_NATIVE_PRECISION_V1/native_reference.csv` provides
  414 exact binary native inputs, with independent outputs at those **exact**
  represented inputs; 404 are within the lower domain and 10 are outside it.
- Existing `../EB5_2_A1_3_NATIVE_EVALUATOR_V1/numerical_report.csv` provides
  the previous 48-row compiler/optimization/family/quantity result. V2 never
  edits or regenerates V1.
- Table 8 **linear interpolation between geometric 500-m knots** remains a
  BBTC design *proposal*. Source table rounding is distinct from computation
  roundoff; neither is a real-atmosphere uncertainty estimate.

## Package files

| Path | Purpose |
|---|---|
| `evaluator.h` | Experimental types, statuses, and heavily documented native-family prototypes. |
| `evaluator_driver.c` | Unchanged input/output protocol and error semantics derived from the reviewed V1. |
| `log_ratio/evaluator_{float,double,long_double}.c` | Explicit native log-accumulation implementation. |
| `boundary_bases/evaluator_{float,double,long_double}.c` | Explicit native boundary-state implementation. |
| `verify_boundary_constants.py` | Reproduce 42 constants using the scientific reference, verify embedded literals. |
| `run_evaluation.py` | Recompile and validate both variants against the 414 A1.2 vectors. |
| `compare_experiments.py` | Create a 96-row max-ULP comparison with the preserved V1 report. |
| `run_sanitizers.py` | Compile and test both variants under GCC/Clang ASan/UBSan. |
| `REVIEW_NOTES.md` | Accuracy interpretation, risks, and next scientific tests. |
| `SHA256SUMS` | Hashes for source files and documentation, excluding generated measurements. |

## Run from this package directory

Requirements: Python 3.10+, C23 GCC and Clang, a C math library, native
nearest-even rounding, and the previously accepted **research files** in
sibling directories. There are no Python dependencies, implicit downloads,
network requests, persistent binaries, or changes to production BBTC sources.

```sh
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 verify_boundary_constants.py --verify
PYTHONDONTWRITEBYTECODE=1 python3 run_evaluation.py --write
PYTHONDONTWRITEBYTECODE=1 python3 run_evaluation.py --verify
PYTHONDONTWRITEBYTECODE=1 python3 compare_experiments.py --write
PYTHONDONTWRITEBYTECODE=1 python3 compare_experiments.py --verify
PYTHONDONTWRITEBYTECODE=1 python3 run_sanitizers.py --verify
```

`--write` is **exclusive-create** and fails if the output already exists;
`--verify` regenerates observations and requires byte-for-byte equality on
this toolchain/ABI/math-library configuration. If an interrupted run has
created only some outputs, inspect the files rather than rerunning `--write`
blindly. The three generated research files are:
`log_ratio_report.csv`, `boundary_bases_report.csv`, `comparison_report.csv`.
They are **machine-dependent evidence**, generated locally and excluded from
`SHA256SUMS` to avoid accidental cross-machine canonicalization.

## Initial results (Debian GCC 14.2 and Clang 17, 64-bit x86 extended long double)

Worst absolute error measured **in output ULP units** across GCC/Clang,
`-O0`/`-O2`, and four quantities, using the exact native binary inputs:

| Native family | V1 repeated pressure products | V2 `log_ratio` | V2 `boundary_bases` |
|---|---:|---:|---:|
| `float` | 22.3166 | 26.2631 | 15.2273 |
| `double` | 37.0659 | 52.0659 | 16.8836 |
| `long double` | 16.8143 | 25.0138 | 19.0138 |

A 96-row comparison additionally records, per compiler/configuration/quantity,
that `log_ratio` had **0 improved, 24 regressed, 24 unchanged maxima**,
while `boundary_bases` had **24 improved, 8 regressed, 16 unchanged maxima**.
Do not interpret these as pointwise improvements: the worst altitude may differ
between algorithms. Input set is also too small to establish production limits.

**Next scientific work:** add dense stratified and adversarial boundary test
altitudes; investigate rounding sources, particularly extended precision;
measure continuity and execution costs; select a method only after independent
cross-platform measurements and documented numerical tolerance decisions.
