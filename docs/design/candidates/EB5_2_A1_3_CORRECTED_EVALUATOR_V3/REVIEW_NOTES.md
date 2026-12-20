# EB5.2 A1.3 V3 — Review Notes and Acceptance Boundaries

**Experiment, not final numerical acceptance or a production patch.**

1. **Exact layer semantics:** use proven upward-rounded geometric thresholds
   for each native format. This resolves the prior native-`H(z)` versus exact
   boundary classification disagreement. The temperature/pressure equations
   still use the nominal USSA76 lower-atmosphere layers.
2. **Why FMA may help:** `H(z)` and `H_b` are nearly equal near boundaries.
   Native subtraction often loses the tiny offset needed by the pressure law.
   The exact identity in README avoids that cancellation; `fma*` reduces
   numerator rounding. For `float`, `R*H_b` may itself round, so the empirical
   result still needs source-backed assessment, rather than a claim of exactness.
3. **Pressure monotonicity:** prior V2 fixed-base double showed one upward
   1-ULP pressure step across the 11 km geopotential threshold under all four
   compiler configurations. This is a conditional acceptance blocker, not a
   sanitizer or reproducibility defect. No post-hoc pressure clamp is allowed.
4. **What can and cannot be concluded:** no compiler, optimization flag,
   implementation, or sample set by itself proves a global tolerance bound.
   Tests record worst ULP/relative errors and whether evaluated boundary
   pairs rise; later contracts must set tolerances with explicit rationale
   and verify on additional platforms and math libraries.
5. **Format dependence:** the binary32/binary64/extended80 thresholds were
   derived by an independent rational oracle. C23 compile-time assertions
   reject other profiles. Future implementations require a portable exact
   threshold construction or validated dispatch, not silent type promotion.
6. **No implicit physics creep:** this is dry 0–86 km USSA76 lower atmosphere;
   no weather lookup, projectile trajectory, humidity, or species-resolved
   thermosphere. 86–1000 km belongs to the separately gated A2 model.
7. **Source tracing:** verified V2 layer states, A1 scientific oracle, exact
   rational boundary thresholds, and dense stress dataset are all read from
   earlier committed research packages. Every source integrity manifest is
   checked before benchmark. The new CSVs are reproducible outputs.

## Decision after running on the user's machine

- If `threshold_fma` resolves the 11 km fixed-base double step without new
  upward pressure/density transitions and improves the overall numerical
  comparison, prefer it for **further A1 acceptance review**, not immediate
  master-contract insertion.
- Examine boundary residuals and worst-case outputs per family before setting
  tolerances. Passing the status checks alone is insufficient.
- Investigate especially any native-family spikes caused by source constants,
  intermediate precision, `libm`, or cancellation.
- Complete the separate scientific source-table/86 km upper-boundary audit.

The goal is one evidence-backed lower-atmosphere selection rather than an
unending series of algorithmic rewrites.

## Initial measured results (GCC 14.2, Clang 17, `-O0` / `-O2`)

All configurations evaluated the 9,300 input records, comprising 9,282
supported states and 18 out-of-domain negative/upper-neighbor inputs.
Across all four atmospheric output quantities:

| Type | Threshold-only worst ULP | Threshold + FMA worst ULP | FMA max relative error |
|---|---:|---:|---:|
| `float` | 21.679 | **8.289** | 5.15e-7 |
| `double` | 19.319 | **9.482** | 1.06e-15 |
| `long double` | 24.595 | **7.126** | 4.59e-19 |

At the 18 native transition pairs in each of the four configurations:

- Threshold-only: 8 upward-pressure observations (four at double 11 km,
  four at long-double 71 km), and 4 upward-density observations
  (all at long-double 71 km).
- Threshold + native FMA: **zero** upward-pressure or upward-density steps
  across the tested 18 transitions per configuration.

The `-O0`/`-O2` error maxima were reproducible in the tested toolchains.
The 250 m lower-atmosphere grid remained monotonically decreasing in
pressure and density in both experiments. All data above are *observations*,
not a proof of universal monotonicity, correctly rounded outputs, valid
scientific state, or a final implementation error bound.

**Interpretation:** The threshold-only strategy corrects layer assignment but
retains the previously observed pressure discontinuity. The FMA strategy also
reduces local-geopotential cancellation and resolves the sampled discontinuities.
This is evidence to **advance the FMA-offset design to acceptance testing**,
not to freeze it without a portability and 86 km scientific handoff review.
