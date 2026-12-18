#!/usr/bin/env python3
"""Run native boundary-probe stress inputs under GCC/Clang ASan and UBSan.

This research-only script verifies that instrumenting the C23 boundary probe
with address or undefined-behavior sanitizers does not change any diagnostic
output for the same already-committed 9,300 native binary input values.

- No production BBTC code is compiled or modified.
- All binaries are temporary.
- Native input conversion and layer comparison are exercised in every build.
- Exact stdout equality is checked against a non-sanitized -O1 build from
  the same compiler; stderr and exit codes are checked for diagnostics.
- Passing sanitizers is not evidence of numerical correctness or source-model
  validity; those are covered by a separate rational-arithmetic oracle.
"""
from __future__ import annotations

import csv
import os
import shutil
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

from analyze_boundaries import STRESS, STRESS_SHA256, SOURCE
import hashlib


def execute(argv, *, data='', environment=None):
    """Capture both streams and reject any compiler or runtime failure."""
    result = subprocess.run(argv, input=data, capture_output=True,
                            text=True, env=environment)
    if result.returncode or result.stderr.strip():
        raise RuntimeError(f'Failed command {argv!r}:\n{result.stdout}\n{result.stderr}')
    return result.stdout


def main():
    if hashlib.sha256(STRESS.read_bytes()).hexdigest() != STRESS_SHA256:
        raise RuntimeError('Stress input source checksum changed')
    with STRESS.open(newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    if len(rows) != 9300:
        raise RuntimeError('Unexpected native stress input inventory')
    payload = ''.join(f"{r['family']}\t{r['exact_hex_altitude_m']}\n"
                      for r in rows)
    flags = ['-std=c23', '-O1', '-Wall', '-Wextra', '-Wpedantic', '-Werror',
             '-fno-fast-math', '-ffp-contract=off', str(SOURCE), '-lm']
    with TemporaryDirectory(prefix='eb52_boundary_sanitizer_') as td:
        for compiler in ('gcc', 'clang'):
            if not shutil.which(compiler):
                raise RuntimeError(f'Compiler not present: {compiler}')
            baseline = str(Path(td) / (compiler + '_baseline'))
            execute([compiler, *flags, '-o', baseline])
            original = execute([baseline], data=payload)
            if len(original.splitlines()) != 9300:
                raise RuntimeError('Baseline sanitizer input coverage was incomplete')
            for sanitizer in ('address', 'undefined'):
                output = str(Path(td) / f'{compiler}_{sanitizer}')
                execute([compiler, *flags, '-g', f'-fsanitize={sanitizer}',
                         '-fno-omit-frame-pointer', '-o', output])
                env = dict(os.environ,
                           ASAN_OPTIONS='detect_leaks=1:halt_on_error=1',
                           UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1')
                observed = execute([output], data=payload, environment=env)
                if observed != original:
                    raise RuntimeError(f'{compiler} {sanitizer} changed boundary diagnostics')
                print(f'PASS: {compiler} {sanitizer}: 9300 native inputs; '
                      'byte-identical baseline output; no sanitizer findings')
    print('PASS: 4 probe sanitizer configurations')


if __name__ == '__main__':
    main()
