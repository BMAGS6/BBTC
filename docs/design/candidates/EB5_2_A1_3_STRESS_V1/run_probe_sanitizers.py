#!/usr/bin/env python3
"""Sanitize only the NEW native altitude-input probe, not the sealed evaluators.

The original evaluators already have independently published GCC/Clang ASan
and UBSan runs in V1/V2. This supplementary sweep checks our new C23 streaming
parser and native nextafter generator against all 620 source-defined anchors.

Four isolated temporary binaries are compiled: GCC/Clang each with ASan or
UBSan. Every binary must return 9,300 correctly ordered binary altitude inputs.
The checks compare exact numerical values, not just successful exit codes.
No files are modified and no binaries are installed into the repository.
"""

from __future__ import annotations

import csv
import io
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

import generate_stress

BASE = Path(__file__).resolve().parent


def invoke(command: list[str], stdin: str = '') -> str:
    """Run a local sanitizer program and preserve stdout/stderr on failure."""
    result = subprocess.run(command, input=stdin, capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(f'Sanitizer process returned {result.returncode}: {command!r}\n'
                           f'{result.stdout}\n{result.stderr}')
    return result.stdout


def main() -> None:
    """Compare exact probe numbers against the existing stress reference."""
    oracle = generate_stress.verified_import(
        generate_stress.ORACLE_DIR / 'generate_oracle.py', 'eb52_stress_san_oracle')
    binary = generate_stress.verified_import(
        generate_stress.NATIVE_DIR / 'run_native_precision.py',
        'eb52_stress_san_binary_decoder')
    seeds = generate_stress.anchors(oracle)
    stdin = ''.join(f'{case_id}\t{altitude}\n' for case_id, _, altitude in seeds)
    with (BASE / 'stress_reference.csv').open(newline='', encoding='utf-8') as file:
        expected = list(csv.DictReader(file))
    for compiler in ('gcc', 'clang'):
        for sanitizer in ('address', 'undefined'):
            with TemporaryDirectory(prefix='eb52_stress_sanitizer_') as directory:
                exe = str(Path(directory) / 'stress_probe')
                invoke([compiler, '-std=c23', '-O1', '-g', '-Wall', '-Wextra',
                        '-Wpedantic', '-Werror', '-fno-fast-math',
                        '-ffp-contract=off', '-fno-omit-frame-pointer',
                        f'-fsanitize={sanitizer}', str(BASE / 'stress_probe.c'),
                        '-lm', '-o', exe])
                output = invoke([exe], stdin)
            rows = list(csv.DictReader(io.StringIO(output)))
            if len(rows) != len(expected):
                raise RuntimeError('Sanitized probe dropped source inputs')
            for observed, reference in zip(rows, expected, strict=True):
                for field in ('case_id', 'family', 'offset'):
                    if observed[field] != reference[field]:
                        raise RuntimeError('Sanitized native input order changed')
                # Do not require GCC/Clang to choose identical textual %a
                # spelling; independently decode exact mathematical inputs.
                measured = binary.exact_decimal_from_hex(observed['exact_hex_altitude_m'])
                ideal = binary.exact_decimal_from_hex(reference['exact_hex_altitude_m'])
                if measured != ideal:
                    raise RuntimeError('Sanitized nextafter input changed')
            print(f'PASS: {compiler} {sanitizer}: {len(rows)} native inputs, no sanitizer diagnostics')
    print('PASS: all four C23 probe sanitizer configurations')


if __name__ == '__main__':
    main()
