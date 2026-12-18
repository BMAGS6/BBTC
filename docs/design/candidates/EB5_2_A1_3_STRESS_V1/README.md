# EB5.2 A1.3 — Expanded native atmospheric numerical stress suite V1

> **UNACCEPTED NUMERICAL RESEARCH.** This package benchmarks independently
> preserved C23 atmosphere experiments. It does NOT change BBTC production
> code, accept an atmosphere contract, or establish a universal error bound.

## Research purpose

The initial A1.2 reference dataset tested 414 native altitude inputs from 46
scientific checkpoints. Those tests are indispensable for source validation but
cannot establish how an algorithm performs through the entire **0–86,000 m**
geometric lower-atmosphere domain. This test intentionally expands coverage to
**620 altitude anchors**, each converted independently to native `float`,
`double`, and `long double`. For each native input it records the **-4, -1, 0,
+1, +4** `nextafter*` neighbors: **9,300 exact native input vectors**.

The lower-atmosphere reference is the prior independently verified 70-digit
`decimal.Decimal` model, **not** any native C evaluator. The precise input to
the reference is reconstructed from each C `%a`/`%La` hexadecimal value;
Python's binary64 does **not** silently demote `long double`.

The stress test compares three independently compiled variants:

1. `../EB5_2_A1_3_NATIVE_EVALUATOR_V1`: baseline layer-by-layer pressure;
2. `../EB5_2_A1_3_NATIVE_EVALUATOR_V2/log_ratio`: log-ratio accumulation;
3. `../EB5_2_A1_3_NATIVE_EVALUATOR_V2/boundary_bases`: immutable layer bases.

Each variant compiles its native `float`, `double`, and `long double` source
alongside its original reviewed experimental `evaluator_driver.c`. We do NOT
copy, modify, or reformat those previously checkpointed files. In particular,
the user's C23 digit separators, typed literals, scientific constant macros,
unbraced single-statement `if`/`else`, and extensive Doxygen remain intact.

## Deterministic coverage

| Altitude anchor category | Number | Construction |
|---|---:|---|
| Geometric grid | 345 | Every 250 m, including both endpoints |
| Interior modular sequence | 256 | `1 + ((i * 12719 + 13) % 85999)`, `i=0..255` |
| Layer transitions | 6 | H = 11, 20, 32, 47, 51, 71 km, converted to geometric z |
| Molecular-weight table knots | 13 | Every 500 m from 80 through 86 km |
| **Total** | **620** | **5 native neighbors × 3 families = 9,300 vectors** |

There are **9,282 supported** and **18 intentionally out-of-domain** input
vectors on the tested x86 ABI. Some categories coincide at an actual altitude;
they remain distinct cases to permit independent coverage audits. Offset is
native **ULP position**, not a fixed physical distance.

## Included files

| File | Purpose |
|---|---|
| `stress_probe.c` | Heavily documented standalone C23 native input and `nextafter*` probe |
| `generate_stress.py` | Verify original oracle, create independent scientific references |
| `benchmark_stress.py` | Compile three original evaluators across GCC/Clang O0/O2, validate every result, quantify errors |
| `test_stress.py` | Validate full case coverage, exact binary domain, statuses, summary completeness |
| `run_probe_sanitizers.py` | GCC/Clang ASan/UBSan specifically for the new C23 stress probe |
| `REVIEW_NOTES.md` | Findings, interpretation, risks, and further work |
| `SHA256SUMS` | Hashes of source, scripts, and documentation only |

The scripts create **three additional files exclusively** on first run:
`stress_reference.csv`, `stress_summary.csv`, and `stress_pairwise.csv`. These
machine-specific generated CSVs are evidence, not immutable source. They are
not pre-packaged and are excluded from the source checksum manifest.

## Verification procedure

Run from this package directory **after** prior A1 oracle, native precision,
Evaluator V1, and Evaluator V2 directories are installed beside this one:

```sh
sha256sum --check SHA256SUMS

PYTHONDONTWRITEBYTECODE=1 python3 generate_stress.py --write
PYTHONDONTWRITEBYTECODE=1 python3 generate_stress.py --verify

PYTHONDONTWRITEBYTECODE=1 python3 benchmark_stress.py --write
PYTHONDONTWRITEBYTECODE=1 python3 benchmark_stress.py --verify

PYTHONDONTWRITEBYTECODE=1 python3 test_stress.py
PYTHONDONTWRITEBYTECODE=1 python3 run_probe_sanitizers.py
```

Requires a local Python 3.10+ runtime, GCC/Clang with C23 support, standard
`libm`, and a C ABI matching the previously recorded `precision_profile.csv`.
No third-party Python packages, network access, or source modifications.

**Do not run `--write` twice.** Generated CSVs are created in exclusive-create
mode and never silently overwritten. If a run fails mid-way, inspect present
outputs and resume from the failing step, or stop and review them.

All sources compile with `-std=c23 -Wall -Wextra -Wpedantic -Werror`, with
`-fno-fast-math` and `-ffp-contract=off`. The C23 probe additionally checks
`FE_TONEAREST`. Every evaluator build checks its C self-test, native ABI,
complete status stream, positive atmospheric outputs, and exact-zero failures.
The 250 m grid must have strictly declining pressure and density. All four
outputs are checked against the independent high-precision reference; **0.1%**
is only a deliberately loose catastrophic-error alarm, *not* an accepted BBTC
numerical tolerance.

## Output interpretation

- `stress_summary.csv`: one maximum-error summary for each strategy/compiler/
  optimization/family/output: **144 rows**. Records the precise worst-case
  location, maximum ULP, maximum relative error, and maximum absolute error.
- `stress_pairwise.csv`: **96 rows** for V2 against V1 by configuration and
  quantity. Counts how many **individual supported inputs** are closer to the
  independent Decimal ideal (`variant_better`), farther (`variant_worse`), or
  exactly equal in absolute error (`equal_error`). The three counts always sum
  to the number of supported inputs in that family.

A smaller maximum error does NOT imply every sample improves. Conversely, many
pointwise wins do NOT establish that worst-case risk is acceptable. Both are
necessary, and neither is sufficient, before choosing a production algorithm.

## Scientific provenance and boundaries

- *U.S. Standard Atmosphere, 1976*, NASA-TM-X-74335 / NOAA-S/T-76-1562,
  Part 1 Eqs. 18, 33a/b, 42, 50 and Tables 2, 4, 8.
- Historical nominal coefficients are verified by
  `../EB5_2_A1_ORACLE_V1/generate_oracle.py` and its `SHA256SUMS`.
- Molecular-weight linear interpolation between 500 m geometric knots is a
  **provisional BBTC policy**, not an independently prescribed source method.
- The output sound speed is a **formal lower-model coefficient**; it is not
  evidence of continuum applicability in rarefied regions.
- The model does not predict actual weather, humidity, wind, thermosphere,
  or exosphere conditions, and this package implements no projectile dynamics.

The next science gate is to investigate the error origin, confirm boundary
continuity in native precision, and propose **quantity/precision-specific
acceptance tolerances** with separately documented source precision.
