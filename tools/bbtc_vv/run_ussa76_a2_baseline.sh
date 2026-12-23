#!/usr/bin/env bash
# A2-VVUQ-1a: reproducible, developer-only upper-atmosphere baseline capture.
#
# Scope: build and test the current opt-in A1/A2 stack, then measure the
# unmodified A2 result at fixed geometric-altitude probes. This runner does
# not implement ballistic drag, fit any atmospheric model, or declare an
# accuracy/real-time qualification. Timings are descriptive observations.
#
# All generated files live outside the source tree by default. No production
# CMake files or public API are modified. The optional BBTC_VVUQ directory is
# deliberately not built: this standalone probe belongs beside those tools,
# not inside the sealed comparison/test library.
#
# Usage (from any directory):
#   bash tools/bbtc_vv/run_ussa76_a2_baseline.sh
#   BBTC_A2_BENCH_REPETITIONS=20 bash tools/bbtc_vv/run_ussa76_a2_baseline.sh
#   BBTC_A2_BENCH_PERF=required bash tools/bbtc_vv/run_ussa76_a2_baseline.sh
#
# Optional Linux perf mode: auto (default), off, or required. "auto" probes
# user-space hardware counters, records them when permitted, and otherwise
# preserves latency CSVs while recording why perf was unavailable. It never
# changes perf_event_paranoid or invokes sudo.
#
# Requires Linux x86-64, CMake, Ninja, GCC/G++, Clang/Clang++, and POSIX time.
set -euo pipefail

SOURCE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
OUTPUT_ROOT="${BBTC_A2_BENCH_OUTPUT_DIR:-${HOME}/BBTC_Research/A2_VVUQ_1a}"
REPETITIONS="${BBTC_A2_BENCH_REPETITIONS:-20}"
PERF_MODE="${BBTC_A2_BENCH_PERF:-auto}"
PERF_REPEATS="${BBTC_A2_PERF_REPEATS:-3}"
PERF_EVALUATIONS="${BBTC_A2_PERF_EVALUATIONS:-40}"
PERF_ALTITUDES="${BBTC_A2_PERF_ALTITUDES:-120000 500000 1000000}"
PERF_EVENTS="cycles:u,instructions:u,branches:u,branch-misses:u,cache-misses:u"
BENCH_CPU="${BBTC_A2_BENCH_CPU:-}"

if [[ ! "$REPETITIONS" =~ ^[0-9]+$ ]] ||
   (( 10#$REPETITIONS < 1 || 10#$REPETITIONS > 100000 )); then
    printf 'error: repetitions must be an integer from 1 to 100000\n' >&2
    exit 2
fi

# Restrict perf controls to ordinary data, not shell code. All settings are
# subsequently passed as quoted arguments: the script never uses eval.
if [[ "$PERF_MODE" != auto && "$PERF_MODE" != off && "$PERF_MODE" != required ]]; then
    printf 'error: BBTC_A2_BENCH_PERF must be auto, off, or required\n' >&2
    exit 2
fi
for count in "$PERF_REPEATS" "$PERF_EVALUATIONS"; do
    if [[ ! "$count" =~ ^[0-9]+$ ]] || (( 10#$count < 1 || 10#$count > 100000 )); then
        printf 'error: perf repetition/evaluation counts must be in [1,100000]\n' >&2
        exit 2
    fi
done
if [[ -n "$BENCH_CPU" && ! "$BENCH_CPU" =~ ^[0-9]+$ ]]; then
    printf 'error: BBTC_A2_BENCH_CPU must be an unsigned logical CPU index\n' >&2
    exit 2
fi
if [[ -n "$BENCH_CPU" ]] && ! command -v taskset >/dev/null 2>&1; then
    printf 'error: taskset is needed when BBTC_A2_BENCH_CPU is set\n' >&2
    exit 2
fi

# This probe list is deliberately limited to documented, source-relevant
# geometric altitudes so workloads are comparable between runs.
read -r -a PERF_ALTITUDE_ARRAY <<< "$PERF_ALTITUDES"
if (( ${#PERF_ALTITUDE_ARRAY[@]} == 0 )); then
    printf 'error: BBTC_A2_PERF_ALTITUDES cannot be empty\n' >&2
    exit 2
fi
for altitude in "${PERF_ALTITUDE_ARRAY[@]}"; do
    case "$altitude" in
        86000|91000|95000|100000|110000|115000|120000|150000|200000|300000|500000|1000000) ;;
        *) printf 'error: unsupported perf probe altitude: %s\n' "$altitude" >&2; exit 2 ;;
    esac
done

# A caller-supplied logical CPU is a reproducibility aid, not a requirement.
BENCH_PREFIX=()
if [[ -n "$BENCH_CPU" ]]; then
    BENCH_PREFIX=(taskset -c "$BENCH_CPU")
fi

for tool in cmake ninja gcc g++ clang clang++ git; do
    if ! command -v "$tool" >/dev/null 2>&1; then
        printf 'error: required tool not found: %s\n' "$tool" >&2
        exit 2
    fi
done

mkdir -p -- "$OUTPUT_ROOT"

# Exact source revision and working-tree status are essential evidence. A
# dirty tree is supported (for pre-commit testing) but is explicitly marked.
{
    printf 'source_root=%s\n' "$SOURCE_ROOT"
    printf 'commit=%s\n' "$(git -C "$SOURCE_ROOT" rev-parse HEAD)"
    printf 'branch=%s\n' "$(git -C "$SOURCE_ROOT" branch --show-current)"
    printf 'build_type=Release\n'
    printf 'repetitions=%s\n' "$REPETITIONS"
    printf 'perf_mode=%s\n' "$PERF_MODE"
    printf 'perf_repeats=%s\n' "$PERF_REPEATS"
    printf 'perf_evaluations=%s\n' "$PERF_EVALUATIONS"
    printf 'perf_altitudes_m=%s\n' "$PERF_ALTITUDES"
    printf 'perf_events=%s\n' "$PERF_EVENTS"
    printf 'pinned_logical_cpu=%s\n' "${BENCH_CPU:-none}"
    printf 'perf_event_paranoid=%s\n' "$(cat /proc/sys/kernel/perf_event_paranoid 2>/dev/null || printf 'unavailable')"
    if command -v perf >/dev/null 2>&1; then
        printf 'perf_version=%s\n' "$(perf --version)"
    else
        printf 'perf_version=not installed\n'
    fi
    printf 'kernel=%s\n' "$(uname -srmo)"
    printf 'git_status_short_begin\n'
    git -C "$SOURCE_ROOT" status --short
    printf 'git_status_short_end\n'
    printf 'gcc=%s\n' "$(gcc --version | head -n 1)"
    printf 'clang=%s\n' "$(clang --version | head -n 1)"
} > "$OUTPUT_ROOT/metadata.txt"

for compiler in gcc clang; do
    if [[ "$compiler" == gcc ]]; then
        cc=gcc
        cxx=g++
        fp_flags=(-frounding-math -ftrapping-math -fexcess-precision=standard)
    else
        cc=clang
        cxx=clang++
        fp_flags=(-ffp-model=strict)
    fi

    build_dir="$OUTPUT_ROOT/build_${compiler}_release"
    printf '\n=== Configure / build / test: %s ===\n' "$compiler"
    cmake -S "$SOURCE_ROOT" -B "$build_dir" -G Ninja \
        -DCMAKE_C_COMPILER="$cc" \
        -DCMAKE_CXX_COMPILER="$cxx" \
        -DCMAKE_BUILD_TYPE=Release \
        -DBBTC_BUILD_TESTS=ON \
        -DBBTC_BUILD_VVUQ=OFF \
        -DBBTC_ENABLE_USSA76_A1=ON \
        -DBBTC_ENABLE_USSA76_A2_TEMPERATURE=ON \
        -DBBTC_ENABLE_USSA76_A2_SPECIES=ON \
        -DBBTC_ENABLE_USSA76_A2_RESULT=ON \
        -DBBTC_ENABLE_USSA76_A2_DISPATCH=ON \
        -DBBTC_ENABLE_USSA76_A2_WORLD=ON

    cmake --build "$build_dir" --parallel
    ctest --test-dir "$build_dir" --output-on-failure \
        | tee "$OUTPUT_ROOT/ctest_${compiler}_release.txt"

    # Link the static production library, but keep benchmark compilation
    # separate: its diagnostics and timing code must never enter bbtc::bbtc.
    "$cc" -std=c2x -O2 -Wall -Wextra -Wpedantic -Werror \
        -fno-fast-math -ffp-contract=off "${fp_flags[@]}" \
        -I "$SOURCE_ROOT/include" \
        "$SOURCE_ROOT/tools/bbtc_vv/ussa76_a2_benchmark.c" \
        "$build_dir/libbbtc.a" -lm \
        -o "$build_dir/ussa76_a2_benchmark"

    "${BENCH_PREFIX[@]}" "$build_dir/ussa76_a2_benchmark" "$REPETITIONS" \
        > "$OUTPUT_ROOT/latency_${compiler}_release.csv"
    printf 'Recorded: %s\n' "$OUTPUT_ROOT/latency_${compiler}_release.csv"

    # perf stat measures aggregate user-space hardware events for *one*
    # precision/altitude at a time. Each -r repetition starts a new process.
    # A separate clock_gettime pass above provides clean per-evaluation time;
    # perf's totals also include process startup/teardown and are not itself
    # an exact per-evaluation cost. The raw stat output is preserved verbatim.
    perf_dir="$OUTPUT_ROOT/perf_${compiler}_release"
    if [[ "$PERF_MODE" == off ]]; then
        printf 'perf_status=disabled\n' > "$OUTPUT_ROOT/perf_${compiler}_status.txt"
        continue
    fi
    if ! command -v perf >/dev/null 2>&1; then
        printf 'perf_status=unavailable: command not installed\n' \
            > "$OUTPUT_ROOT/perf_${compiler}_status.txt"
        if [[ "$PERF_MODE" == required ]]; then
            printf 'error: perf is required but not installed\n' >&2
            exit 1
        fi
        continue
    fi
    mkdir -p -- "$perf_dir"
    probe_file="$OUTPUT_ROOT/perf_${compiler}_probe.txt"
    if ! perf stat -x ';' -e cycles:u,instructions:u -- \
            "${BENCH_PREFIX[@]}" "$build_dir/ussa76_a2_benchmark" \
            "$PERF_EVALUATIONS" --family=double --altitude-m=120000 \
            > /dev/null 2> "$probe_file" \
        || grep -Eq '<not counted>|<not supported>|<not available>|Permission denied|No permission' \
            "$probe_file"; then
        printf 'perf_status=unavailable: hardware-counter probe failed; inspect %s\n' \
            "$probe_file" > "$OUTPUT_ROOT/perf_${compiler}_status.txt"
        printf 'Note: perf hardware counters unavailable for %s; see %s\n' \
            "$compiler" "$probe_file" >&2
        if [[ "$PERF_MODE" == required ]]; then
            exit 1
        fi
        continue
    fi
    printf 'perf_status=available; user-space counters only; see perf_%s_release/\n' \
        "$compiler" > "$OUTPUT_ROOT/perf_${compiler}_status.txt"

    for family in float double long_double; do
        for altitude in "${PERF_ALTITUDE_ARRAY[@]}"; do
            stat_file="$perf_dir/${family}_${altitude}m.stat.csv"
            if ! perf stat -x ';' -r "$PERF_REPEATS" -e "$PERF_EVENTS" \
                -o "$stat_file" -- \
                "${BENCH_PREFIX[@]}" "$build_dir/ussa76_a2_benchmark" \
                "$PERF_EVALUATIONS" "--family=$family" "--altitude-m=$altitude" \
                > /dev/null \
                || grep -Eq '<not counted>|<not supported>|<not available>|Permission denied|No permission' \
                    "$stat_file"; then
                printf 'perf_status=partial: failed at %s %s m; inspect %s\n' \
                    "$family" "$altitude" "$stat_file" \
                    > "$OUTPUT_ROOT/perf_${compiler}_status.txt"
                printf 'Warning: perf failed for %s %s m; inspect %s\n' \
                    "$compiler" "$altitude" "$stat_file" >&2
                if [[ "$PERF_MODE" == required ]]; then
                    exit 1
                fi
                break 2
            fi
        done
    done
    printf 'Recorded perf observations under: %s\n' "$perf_dir"
done

printf '\nBaseline captured under: %s\n' "$OUTPUT_ROOT"
printf 'Do not compare timings from different machines as intrinsic model costs.\n'
