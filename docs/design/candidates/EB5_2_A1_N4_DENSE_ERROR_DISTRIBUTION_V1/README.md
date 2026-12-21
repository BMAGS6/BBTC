# BBTC EB5.2 — A1-N4 Second-Seed Dense Holdout and Per-Layer Error Study V1

> **RESEARCH ONLY. NOT A PUBLIC BBTC API, IMPLEMENTATION ACCEPTANCE,
> GLOBAL ULP BOUND, SCIENTIFIC-MODEL CHANGE, OR PRODUCTION ABI CERTIFICATION.**
>
> Baseline: `a57a7256a3150977d6f467c8586df3ee4c4b6d8d` on
> `rewrite/eb5_2_standalone_atmosphere_contract_v1` (2026-12-21).
> The project owner has explicitly approved **A1-N2D D01–D09** and **A1-N3
> P01–P10**. This study does not propose new scientific or platform policies.

## 1. Purpose and methodological independence

The previous A1-N4 pilot successfully compared the experimental V3 C23
`threshold_fma` evaluator against an **independently written** high-precision
USSA76 A1 oracle. That pilot's 1,728 inputs and four-output results were
published at `e038301da2dd0770a977b836c9207e2ca3a47cfc`. This package
performs a **new, larger numerical coverage experiment** that measures error
**distributions by physical atmospheric layer** rather than only global maxima.

This package deliberately reuses the now-immutable pilot's *scientific
oracle*, exact `Fraction` ↔ C binary-hex serialization, and integer ties-to-
even native-value quantizer. It does **not** rewrite the oracle merely to
produce lower errors. Source-file SHA-256 fingerprints must match before any
Python import. This is a **second independent input experiment using the
same previously independent mathematical oracle**, NOT a second independent
oracle. Do not confuse the two independence claims.

It also verifies the published acceptance record for P01–P10 and every source
hash in the unmodified V3 `SHA256SUMS` manifest. The historical stress CSV is
used only to exclude previously tested *inputs*, never as a pressure,
temperature, density or sound-speed answer key.

## 2. Frozen scientific model and numerical representation

The oracle is the already accepted dry, nominal USSA76 lower model:

- Native geometric altitude `0 <= z <= 86,000 m` (direct A1 evaluation).
- Geopotential transform `H(z) = R*z/(R+z)` with `R=6,356,766 m`.
- Exact represented-native layer criterion `(R-Hb)*z >= R*Hb` for six
  geopotential boundaries at 11, 20, 32, 47, 51, and 71 km. A boundary
  belongs to the *new/upper* layer.
- Seven fixed hydrostatic regions and source-derived nominal pressure bases.
  The independently written oracle integrates bases from sea level, not from
  the V3 C source's precalculated native pressure literals.
- Kinetic temperature `Tkin = q(z)*Tm`, where `q=1` below 80 km and
  `q(z)` is BBTC's accepted **13-knot geometric-height linear interpolant**
  on 80–86 km. The direct A1 nominal endpoint uses exactly `q(86000)=0.999579`.
- Molecular-scale `Tm` appears in `rho=p*M0/(Rstar*Tm)` and the designated
  *formal* sound-speed equation; kinetic T is the reported temperature.
- No A2, humidity, wind, physical high-altitude acoustic-continuum guarantee,
  projectile integration or unapproved 86 km seam smoothing is involved.

The three tested C-native precisions are radix-two `float` (p=24, 4 bytes),
`double` (p=53, 8 bytes), and native x87-style `long double` (p=64, 16 bytes).
Other ABIs must not be interpreted as passing from these results.

Input values remain exact `Fraction` binary rationals until they are fed to
C's `strtof`, `strtod`, or `strtold` as hexadecimal text; outputs return through
`%a`/`%La`, preserving `long double` significance. The high-precision oracle
uses Python `Decimal` at **110 working digits** and a mathematically separate
exact-rational layer decision.

## 3. Locked second-seed input catalog

`run_dense_holdout.py` uses a new independent SHA-256 seed:

`BMAGS-A1-N4-DENSE-HOLDOUT-V1-SECOND-SEED-2026-12-21`

Per each native family:

| Category | Count/type | Scientific purpose |
|---|---:|---|
| `new_stratified` | 1,536 | 192 newly seeded native inputs in each of eight geometric strata |
| `new_near_cut` | 144 | 24 newly seeded inputs within 128 native steps of each of six layer cuts |
| `regression_layer_cut` | 102 | 17 selected native offsets around each of six exact layer cuts |
| `regression_mass_knot` | 211 | 17 native offsets around each of 13 geometric Table 8 knots, with deduplication |
| `regression_domain` | 5 | Sea level and representative domain landmarks, including 80 and 86 km |
| **Total** | **1,998** | Every exact native input is unique within its family |

Across all three families: **5,994 unique cases**, comprising **5,040 fresh
second-seed cases** and **954 deliberately labeled regression cases**.

The novel categories exclude **both** the historical 9,300-vector stress
catalog and the entire previously published A1-N4 pilot catalog, including its
regression inputs. The regression categories may intentionally overlap prior
research. This difference matters when interpreting independent holdout
coverage.

The ordered catalog hash, verified by structural tests, is:

`176a87355efd65d1764ad365bada760e8c4e815696873afe8a5136290f3e1edc`

The seed, catalog hash, number of strata, native format and set of offsets
belong to this version. Changes require a separately named research version;
do not quietly regenerate answers using a different input distribution.

## 4. Exact output comparison and reporting

For each GCC/Clang × `-O0`/`-O2` configuration:

1. Compile **unchanged** V3's three `threshold_fma/evaluator_*.c` files plus
   its original driver with strict C23, `-fno-fast-math`, and
   `-ffp-contract=off`. Do not compile experimental decimal types.
2. Run the original driver self-test and exact native ABI profile check.
3. Evaluate all **5,994** requests; require `SUCCESS`, positive finite
   outputs and a correctly structured response for every valid input.
4. For all four outputs, compute absolute, relative and output-ULP error
   against independently calculated ideal values for the **same exact input**.
5. Report the observed maximum, p95 and p99 ULP per compiler/type/quantity.
   Report maximum and p99 ULP per native family / atmospheric layer / output
   aggregated across the four builds. Include the worst-case exact native
   input as a hexadecimal witness.
6. Print all exceedance counts against the old **provisional** screening
   numbers for diagnostic attention. A zero exceedance count is NOT a passed
   production tolerance or a mathematical global-bound proof.

The output-ULP scale is `2**(floor(log2(observed_positive_output))-(p-1))`.
Nearest-rank p95/p99 quantiles are **empirical descriptive statistics**, not
confidence intervals or guaranteed probabilistic accuracy. Aggregated
per-layer observations include the four builds of each case; do not interpret
those repeated observations as four independent random samples.

The published pilot's screening envelopes remain nonbinding:
`float` T/p/rho/a = 4/16/16/4 ULP; `double` = 4/16/8/4;
`long double` = 4/16/16/4. Passing or failing a screening value does not
amend D01–D09 or approve a production error budget.

## 5. Source files and execution

| File | Responsibility |
|---|---|
| `run_dense_holdout.py` | SHA-locked source validation, fresh exact-native cases, unchanged V3 compile/run, empirical per-layer metrics |
| `test_dense_holdout.py` | Independent structural checks of catalog, cutoff ownership, noncollision properties, quantile definitions |
| `README.md` | Mathematical model, provenance, error interpretation, limitations, reproduction |
| `SHA256SUMS` | Source/document fingerprints (not a signature) |

Install this directory as a **sibling** of
`EB5_2_A1_N4_INDEPENDENT_HOLDOUT_PILOT_V1/` and
`EB5_2_A1_3_CORRECTED_EVALUATOR_V3/` under `docs/design/candidates/`,
alongside the accepted P01–P10 record and historical stress input CSV.

From inside this package:

```sh
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 test_dense_holdout.py
PYTHONDONTWRITEBYTECODE=1 python3 run_dense_holdout.py
```

Python 3.11+, GCC, Clang, a suitable Linux x86-64 libc/libm, and previously
committed V3 and pilot research are required. All temporary executables live
in an automatically removed Python temporary directory. The scripts neither
install software nor write generated reports into the source repository.
Redirect stdout to an outside-repository file to preserve per-host evidence.

## 6. Initial author-side observations, NOT production promises

On the author-side Debian x86-64 environment (GCC 14.2, Clang 17), all four
compiler/optimization configurations passed, totaling 23,976 native
four-output evaluations, or 95,904 output comparisons.

A selection of *observed maxima* across all four builds:

| Family | Tkin ULP | Pressure ULP | Density ULP | Formal sound ULP |
|---|---:|---:|---:|---:|
| `float` | 2.2385 | 7.0759 | 8.3011 | 1.1321 |
| `double` | 1.7922 | 9.5371 | 6.8793 | 1.5495 |
| `long double` | 1.5805 | 7.3850 | 8.1092 | 1.0813 |

No tested result exceeded a **provisional** screening value on that host.
Some larger errors than in the original pilot are expected when increasing
the sample size and concentrating on delicate numerical neighborhoods.
In particular, dense knot neighborhoods expose long-double density errors
that are larger than those observed in the initial pilot. This is a prompt
for future error-source attribution, not an excuse to adjust the oracle.

The current tests are not a certified interval-arithmetic reference and do
not establish a global ULP bound, exact derivative continuity, or cross-ABI
libm behavior. Actual physical atmosphere variability is outside scope.

## 7. Suggested next gate

If the second-seed results reproduce on the project owner's machine, preserve
them as a versioned research checkpoint. Then begin **A1-N4 numerical error
attribution**: separately investigate source base-pressure rounding,
FMA-derived local geopotential differences, `exp`, `log1p`, `sqrt`, native
literal conversion, and the 80–86 km Table 8 interpolation. Consider a
convergence or interval-based oracle cross-check for the worst witnesses.

Only then propose acceptance-grade per-precision accuracy limits and review
integration with the production BBTC A1 API and status contract under A1-N5.
