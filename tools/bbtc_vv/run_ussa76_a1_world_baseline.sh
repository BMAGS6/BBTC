#!/usr/bin/env bash
# A1-VVUQ-1a: developer-only lower atmosphere and game-world latency survey.
#
# No production sources, CMake targets or system settings are modified.
# Reuses the already-tested A2-VVUQ-1a GCC/Clang Release build directories.
# Optional user-only perf stat; all generated evidence lives in the research dir.
#
# Environment:
#   BBTC_A1_OUTPUT_DIR    default ~/BBTC_Research/A1_VVUQ_1a
#   BBTC_A1_BUILD_ROOT    default ~/BBTC_Research/A2_VVUQ_1a
#   BBTC_A1_REPETITIONS   default 100000 (1..1000000)
#   BBTC_A1_PERF          auto (default), off, required
#   BBTC_A1_PERF_REPEATS  default 5
#   BBTC_A1_PERF_EVALUATIONS  default 200000 (1..1000000)
#   BBTC_A1_CPU           optional logical CPU index for taskset
set -euo pipefail

SOURCE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
OUTPUT_ROOT="${BBTC_A1_OUTPUT_DIR:-${HOME}/BBTC_Research/A1_VVUQ_1a}"
BUILD_ROOT="${BBTC_A1_BUILD_ROOT:-${HOME}/BBTC_Research/A2_VVUQ_1a}"
REPS="${BBTC_A1_REPETITIONS:-100000}"
PERF="${BBTC_A1_PERF:-auto}"
PERF_REPEATS="${BBTC_A1_PERF_REPEATS:-5}"
PERF_EVALS="${BBTC_A1_PERF_EVALUATIONS:-200000}"
CPU="${BBTC_A1_CPU:-}"

for setting in "$REPS" "$PERF_REPEATS" "$PERF_EVALS"; do
    if [[ ! "$setting" =~ ^[0-9]+$ ]] || (( 10#$setting < 1 || 10#$setting > 1000000 )); then
        printf 'error: repetition counts must be 1..1000000\n' >&2
        exit 2
    fi
done
case "$PERF" in auto|off|required) ;; *) printf 'error: BBTC_A1_PERF must be auto, off or required\n' >&2; exit 2 ;; esac
if [[ -n "$CPU" && ! "$CPU" =~ ^[0-9]+$ ]]; then
    printf 'error: BBTC_A1_CPU must be a logical CPU index\n' >&2
    exit 2
fi
if [[ -n "$CPU" ]] && ! command -v taskset >/dev/null 2>&1; then
    printf 'error: taskset not installed\n' >&2
    exit 2
fi
BENCH_PREFIX=()
if [[ -n "$CPU" ]]; then BENCH_PREFIX=(taskset -c "$CPU"); fi
for tool in cmake ctest gcc clang git; do
    command -v "$tool" >/dev/null 2>&1 || { printf 'error: missing %s\n' "$tool" >&2; exit 2; }
done

mkdir -p -- "$OUTPUT_ROOT"
{
    printf 'source_root=%s\n' "$SOURCE_ROOT"
    printf 'commit=%s\n' "$(git -C "$SOURCE_ROOT" rev-parse HEAD)"
    printf 'branch=%s\n' "$(git -C "$SOURCE_ROOT" branch --show-current)"
    printf 'kernel=%s\n' "$(uname -srmo)"
    printf 'cpu_affinity=%s\n' "${CPU:-none}"
    printf 'repetitions=%s\n' "$REPS"
    printf 'perf_mode=%s\n' "$PERF"
    printf 'perf_evaluations=%s\n' "$PERF_EVALS"
    printf 'perf_event_paranoid=%s\n' "$(cat /proc/sys/kernel/perf_event_paranoid 2>/dev/null || printf 'unavailable')"
    printf 'gcc=%s\n' "$(gcc --version | head -n 1)"
    printf 'clang=%s\n' "$(clang --version | head -n 1)"
    printf 'git_status_begin\n'
    git -C "$SOURCE_ROOT" status --short
    printf 'git_status_end\n'
} > "$OUTPUT_ROOT/metadata.txt"

for compiler in gcc clang; do
    build_dir="$BUILD_ROOT/build_${compiler}_release"
    if [[ ! -f "$build_dir/libbbtc.a" || ! -f "$build_dir/CMakeCache.txt" ]]; then
        printf 'error: missing tested %s Release build at %s\n' "$compiler" "$build_dir" >&2
        exit 1
    fi
    for name in A1 A2_DISPATCH A2_WORLD; do
        if ! grep -q "^BBTC_ENABLE_USSA76_${name}:BOOL=ON" "$build_dir/CMakeCache.txt"; then
            printf 'error: %s does not have BBTC_ENABLE_USSA76_%s=ON\n' "$build_dir" "$name" >&2
            exit 1
        fi
    done
    printf '\n=== Verify/rebuild %s Release A1/world tests ===\n' "$compiler"
    cmake --build "$build_dir" --parallel
    ctest --test-dir "$build_dir" \
        -R '^bbtc\.eb_ussa76_(a1|a1_contract|a1_provider|a2_dispatch|a2_world)(_cpp)?$' \
        --output-on-failure | tee "$OUTPUT_ROOT/ctest_${compiler}.txt"

    if [[ "$compiler" == gcc ]]; then
        cc=gcc
        fp_flags=(-frounding-math -ftrapping-math -fexcess-precision=standard)
    else
        cc=clang
        fp_flags=(-ffp-model=strict)
    fi

    binary="$build_dir/ussa76_a1_world_benchmark"
    "$cc" -std=c2x -O2 -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror \
        -fno-fast-math -ffp-contract=off "${fp_flags[@]}" \
        -I "$SOURCE_ROOT/include" \
        "$SOURCE_ROOT/tools/bbtc_vv/ussa76_a1_world_benchmark.c" \
        "$build_dir/libbbtc.a" -lm \
        -o "$binary"

    "${BENCH_PREFIX[@]}" "$binary" "$REPS" > "$OUTPUT_ROOT/latency_${compiler}_a1_world.csv"
    printf 'Recorded %s\n' "$OUTPUT_ROOT/latency_${compiler}_a1_world.csv"

    if [[ "$PERF" == off ]]; then continue; fi
    if ! command -v perf >/dev/null 2>&1; then
        printf 'perf not available\n' > "$OUTPUT_ROOT/perf_${compiler}_status.txt"
        [[ "$PERF" != required ]] || exit 1
        continue
    fi
    for family in float double long_double; do
        stat="$OUTPUT_ROOT/perf_${compiler}_${family}_world_1000m.csv"
        if ! perf stat -x ';' -r "$PERF_REPEATS" \
            -e cycles:u,instructions:u,branches:u,branch-misses:u,cache-misses:u \
            -o "$stat" -- \
            "${BENCH_PREFIX[@]}" "$binary" "$PERF_EVALS" \
            "--family=$family" --path=world --altitude-m=1000 > /dev/null \
            || grep -Eq '<not counted>|<not supported>|<not available>|Permission denied|No permission|Failure to open event' "$stat"; then
            printf 'perf unavailable for %s %s; inspect %s\n' "$compiler" "$family" "$stat" \
                > "$OUTPUT_ROOT/perf_${compiler}_status.txt"
            [[ "$PERF" != required ]] || exit 1
            break
        fi
    done
    if [[ ! -f "$OUTPUT_ROOT/perf_${compiler}_status.txt" ]]; then
        printf 'perf measurements recorded\n' > "$OUTPUT_ROOT/perf_${compiler}_status.txt"
    fi
done
printf '\nA1/world observational baseline: %s\n' "$OUTPUT_ROOT"
