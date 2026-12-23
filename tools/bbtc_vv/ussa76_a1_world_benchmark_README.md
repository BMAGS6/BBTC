# A1-VVUQ-1a — Lower-atmosphere world-coordinate performance baseline

**Scope:** developer-only observation of existing USSA76 A1 evaluation under
three paths: directly, via altitude dispatch, and via the full world-coordinate
adapter. No new atmosphere equations, physics optimizations, public API or
production CMake changes.

## Run

Finish and commit the A2-VVUQ-1a/1b benchmark and EB4.2 test fix first. Then,
from the BBTC repo checkout, run:

```sh
bash tools/bbtc_vv/run_ussa76_a1_world_baseline.sh
```

The runner reuses the previously built `~/BBTC_Research/A2_VVUQ_1a/
build_{gcc,clang}_release` directories (configure and test those builds using
the A2-VVUQ runner first). The `BBTC_ENABLE_USSA76_A1`,
`BBTC_ENABLE_USSA76_A2_DISPATCH`, and `BBTC_ENABLE_USSA76_A2_WORLD` options
must be enabled. There is no silent fallback to a different build. The runner
rebuilds any changed targets and reruns the focused A1/dispatch/world tests.

The compiled executable accepts `[repetitions]`, `--family=`, `--path=`, and
`--altitude-m=`. Example:

```sh
$HOME/BBTC_Research/A2_VVUQ_1a/build_gcc_release/ussa76_a1_world_benchmark \
    200000 --family=double --path=world --altitude-m=1000
```

The runner accepts `BBTC_A1_OUTPUT_DIR`, `BBTC_A1_BUILD_ROOT`,
`BBTC_A1_REPETITIONS`, `BBTC_A1_PERF` (`auto`, `off`, or `required`),
`BBTC_A1_PERF_REPEATS`, `BBTC_A1_PERF_EVALUATIONS`, and optionally
`BBTC_A1_CPU` (logical processor for `taskset -c`).

## Artifacts

- `latency_gcc_a1_world.csv`, `latency_clang_a1_world.csv`: observations of
  direct, dispatch, and world paths at 0, 1, 5, 11, 20, 50, 85, 85.999, and
  86 km. All three precision families run independently.
- `perf_<compiler>_<family>_world_1000m.csv`: optional Linux `perf stat`
  user-mode hardware counters for 1-km world-coordinate requests, with
  multiple independent processes via `perf -r`. May be unavailable because
  of kernel permissions or PMU support. No sysctl changes are made.
- `ctest_<compiler>.txt` and `metadata.txt`: focused test results, source
  revision, status, toolchain, and environment metadata.

## Methodology and limitations

- A1 initialization is **outside** the timed loop; this benchmarks reusable
  immutable context evaluation, consistent with a game engine that constructs
  the reference atmosphere once.
- A single warm-up precedes each timed block. Each call validates a positive
  density and kinetic temperature; the checksum is accumulated in native
  precision and published to a volatile sink outside the block. Checksums
  are **not** independent physical accuracy oracles.
- `CLOCK_MONOTONIC` captures elapsed wall time per block; its ratio to
  repetitions is **one observed block mean**, not a median or 99th-percentile
  latency. Scheduler interruptions, CPU frequency changes and thermal state
  can skew results. Collect repeated independent runs before ranking tiny
  performance differences. The checks and path selection themselves have
  some overhead; all paths use the same checks and test inputs.
- `perf` counts refer to the **whole benchmark process**, including setup and
  teardown. Do not treat total event counts divided by repetitions as an
  exact function-only measurement. It uses a separate larger workload to
  reduce process overhead relative to the timed work.
- The world adapter is the documented local plane-parallel geometric-altitude
  projection. These tests deliberately do not benchmark a globe/geoid model
  or the broader environment-provider/force/integrator pipeline.
- The special A2 86-km zero-integration timing previously seen is **not**
  representative of A1. This probe measures A1 itself on the lower side,
  including at the 86-km dispatch boundary.
- Nothing here establishes independent model accuracy, global numerical error
  bounds, worst-case real-time guarantees, or Cubes of Honor frame budgets.
  End-to-end game physics benchmarks remain a separate qualification step.
