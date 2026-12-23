# A2-VVUQ-1a — Upper-atmosphere performance baseline

This is a **developer-only observational benchmark**, separate from the
production BBTC library and its scientific acceptance criteria. It measures
repeated calls to the A2-P3 *neutral-species result* evaluator at selected
geometric altitudes. It does not generate trajectories or firing solutions.

## Run

From the repository root, after committing A2-P4b:

```sh
bash tools/bbtc_vv/run_ussa76_a2_baseline.sh
```

To repeat with more invocations per altitude, use
`BBTC_A2_BENCH_REPETITIONS=10`. To choose a different output directory, set
`BBTC_A2_BENCH_OUTPUT_DIR=/absolute/path` before invoking the runner.

The script builds and runs the **full 68-test suite** (if that suite remains
unchanged) independently with GCC/G++ and Clang/Clang++, in Release mode with
all experimental atmosphere switches explicitly on. A stopped or failed
CTest is a real failure; the runner exits immediately. Measurements are
recorded only after that compiler's suite passes.

Outputs are written to `${HOME}/BBTC_Research/A2_VVUQ_1a` by default:

| File | Meaning |
| --- | --- |
| `metadata.txt` | Source revision, working tree, compiler versions, OS, repetitions. |
| `ctest_gcc_release.txt` | GCC/G++ Release regression results. |
| `ctest_clang_release.txt` | Clang/Clang++ Release regression results. |
| `latency_gcc_release.csv` | GCC elapsed nanoseconds and cost per evaluation. |
| `latency_clang_release.csv` | Clang elapsed nanoseconds and cost per evaluation. |

Each CSV row identifies the precision family, geometric altitude (m), number
of timed evaluations, elapsed nanoseconds, mean nanoseconds/evaluation, and a
non-oracle temperature checksum. The observable checksum only prevents dead
work; do not use it to establish numerical correctness.

## Interpretation and limitations

- This program reports **wall-clock latency**, not CPU instruction counts,
  branch counts, worst-case execution time, throughput under concurrency, or
  a global upper bound. Sample sizes are deliberately small initially.
- It is a cold-start boundary-and-altitude survey with one per-altitude
  warm-up. Repeat runs to understand variability before comparing compilers.
- CPU governor, turbo, thermal behavior, scheduling, microcode, vectorization,
  math libraries, compiler flags, background processes, and machine topology
  all change the observed numbers.
- A2 evaluates the atmosphere *from its source boundary state* on every
  request. The benchmark intentionally measures that existing behavior, not a
  hypothetical cache or interpolation table.
- The observations do **not** independently validate numerical accuracy or
  justify a continuum aerodynamic closure at high altitude. Those are
  separate VVUQ tasks requiring source-backed witnesses and explicit error
  tolerances.
- The benchmark only covers A2-P3. It does not time the optional world-frame
  projection overhead or the A1 lower-atmosphere evaluator. Their relative
  performance can be measured in later isolated studies.
- Timing must never be asserted as a CTest pass/fail threshold; the developer
  environment is too variable for a stable timing contract.

## Reproducibility conventions

Do not commit generated build trees or CSV evidence to the production source
without a deliberate evidence-review step. Preserve the exact commit hash,
working tree status, build type, and compiler identity alongside any results.
Always compare the *same altitude and native precision family* within the
same host setup. If a later optimization modifies A2 integration, rerun the
source-based accuracy and boundary tests before making a speed claim.

## A2-VVUQ-1b: Release regression fix and optional Linux `perf stat`

The GCC Release regression in the previously accepted EB4.2 provider test was
caused by comparing raw `signbit()` values. ISO C only specifies *zero* for
nonnegative inputs and *some nonzero integer* for negative inputs. GCC can
constant-fold one operand to 1 while emitting a different nonzero sign mask
for another operand, especially for `float` and `long double`. The test now
uses `!!signbit()` on **both** sides; the underlying physics/ABI contract and
signed-zero preservation requirements have not changed. This is a test fix,
not a relaxation of the expected behavior.

After the full CTest suite has passed in each Release build, the runner also
attempts optional hardware-counter measurements using Linux `perf stat`.
It uses **user-mode counters** (`:u`) to accommodate systems configured with
`perf_event_paranoid=2` where access is otherwise permitted. Availability is
still subject to kernel, container, and hardware policy. No sysctl, sudo, or
system permissions are changed by the runner.

| Environment setting | Default | Purpose |
| --- | --- | --- |
| `BBTC_A2_BENCH_PERF` | `auto` | `off` skips profiling; `auto` skips only perf when unavailable; `required` treats unavailable counters as a failure. |
| `BBTC_A2_PERF_REPEATS` | `3` | Independent process repeats by `perf stat -r`. |
| `BBTC_A2_PERF_EVALUATIONS` | `40` | Native evaluator calls within each monitored process. |
| `BBTC_A2_PERF_ALTITUDES` | `120000 500000 1000000` | Space-separated subset of the benchmark's twelve supported altitudes, in metres. |
| `BBTC_A2_BENCH_CPU` | unset | Optional logical CPU index; uses `taskset -c` for both latency and perf workloads, when available. |
| `BBTC_A2_BENCH_REPETITIONS` | `20` | Evaluations per altitude for the uninstrumented latency pass; overrides the older five-call baseline. |

For example:

```sh
BBTC_A2_BENCH_PERF=auto \
BBTC_A2_PERF_REPEATS=5 \
BBTC_A2_PERF_EVALUATIONS=50 \
    bash tools/bbtc_vv/run_ussa76_a2_baseline.sh
```

The runner writes `perf_<compiler>_status.txt` even when the probe cannot access counters.
Permission/probe output appears in `perf_<compiler>_probe.txt`. When perf
works, the raw semicolon-delimited `perf stat` output is stored separately
for each native family and altitude under
`perf_<compiler>_release/<family>_<altitude>m.stat.csv`.

These are **raw** event totals for one process executing one selected work
item repeatedly; for comparison, use matching family/altitude, repeated runs,
and hardware. The `cycles`, `instructions`, branch and cache counters include
process initialization and startup/exit overhead. They are **not** guaranteed
per-evaluation counters, even though the benchmark performs a fixed number of
evaluations. At very low altitudes, startup dominates; use more evaluations or
sample more expensive altitudes for meaningful ratios. `perf -r` also reports
repeat-to-repeat variability, which deserves more attention than one result.

The existing `clock_gettime(CLOCK_MONOTONIC)` latency pass remains the primary
per-altitude timing observation, run *without* perf wrapping. Its CSV schema
is unchanged. The benchmark executable now also accepts two filters:

```sh
./ussa76_a2_benchmark 50 --family=long_double --altitude-m=500000
```

That produces the original CSV header plus exactly one data row. Invalid
family names and altitudes are rejected rather than silently omitted.

For actual function-level hot spots, a future **separate** optional sampling
stage can use `perf record -g`/`perf report`; first determine whether hardware
counters are permitted and which altitude/family deserves attention. Avoid
confusing a high instruction count with bad physics or a failed numerical
validation. The physical accuracy qualification remains an independent task.
