#!/usr/bin/env python3
"""Run sanitizer-compiled C23 atmosphere experiments across all 414 vectors.

Each candidate strategy is compiled separately with either GCC or Clang and
AddressSanitizer or UndefinedBehaviorSanitizer. All executions take place in
TemporaryDirectory; no builds or intermediate artifacts are left in the BBTC
repository. This checks memory/undefined behavior and status handling, but
it does not imply acceptance of numerical precision tolerances.
"""
from __future__ import annotations
import argparse
import csv
import shutil
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

BASE = Path(__file__).resolve().parent
REFERENCE = BASE.parent/'EB5_2_A1_NATIVE_PRECISION_V1'/'native_reference.csv'
STRATEGIES = ('log_ratio', 'boundary_bases')


def checked(argv: list[str], stdin: str | None = None) -> str:
    """Invoke a local compiler/driver, preserving stdout/stderr on failure."""
    completed = subprocess.run(argv, input=stdin, text=True, capture_output=True,
                               check=False)
    if completed.returncode:
        raise RuntimeError(f'Command failed: {argv!r}, exit={completed.returncode}\n'
                           f'out={completed.stdout}\nerr={completed.stderr}')
    return completed.stdout


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify', action='store_true', required=True)
    parser.parse_args()
    if not REFERENCE.exists():
        raise RuntimeError(f'Missing native-reference CSV {REFERENCE}')
    with REFERENCE.open(encoding='utf-8', newline='') as stream:
        cases = list(csv.DictReader(stream))
    if len(cases) != 414 or sum(c['domain'] == 'supported' for c in cases) != 404:
        raise RuntimeError('Unexpected native input-domain reference inventory')
    requests = ''.join(f"{c['family']}\t{c['exact_hex_altitude_m']}\n" for c in cases)

    for strategy in STRATEGIES:
        for compiler in ('gcc', 'clang'):
            if shutil.which(compiler) is None:
                raise RuntimeError(f'Missing compiler {compiler}')
            for sanitizer in ('address', 'undefined'):
                with TemporaryDirectory(prefix='eb52_v2_sanitizers_') as td:
                    exe = str(Path(td)/'candidate')
                    flags = [compiler, '-std=c23', '-O1', '-g', '-Wall', '-Wextra',
                             '-Wpedantic', '-Werror', '-fno-fast-math',
                             '-ffp-contract=off', '-fno-omit-frame-pointer',
                             f'-fsanitize={sanitizer}', '-I', str(BASE),
                             str(BASE/'evaluator_driver.c'),
                             *(str(BASE/strategy/f'evaluator_{family}.c') for family
                               in ('float', 'double', 'long_double')),
                             '-lm', '-o', exe]
                    checked(flags)
                    checked([exe, '--selftest'])
                    raw_lines = checked([exe], stdin=requests).splitlines()
                if len(raw_lines) != 414:
                    raise RuntimeError(f'Incorrect sanitizer line count for {strategy}')
                for case, response in zip(cases, raw_lines, strict=True):
                    fields = response.split('\t')
                    if len(fields) != 5:
                        raise RuntimeError('Malformed sanitized output protocol')
                    expected_status = 0 if case['domain'] == 'supported' else 3
                    if int(fields[0]) != expected_status:
                        raise RuntimeError('Incorrect sanitized output status')
                    if expected_status != 0 and any(
                        # C99 hexadecimal output may encode zero with +0x0p+0.
                        float.fromhex(x) != 0.0 for x in fields[1:] if x != ''
                    ):
                        raise RuntimeError('Nonzero failure sample in sanitized output')
                    if expected_status == 0 and any(x.lower().startswith(('nan','inf'))
                                                      for x in fields[1:]):
                        raise RuntimeError('Nonfinite atmospheric sample')
                print(f'PASS: {strategy} {compiler} {sanitizer}: 414 statuses, '
                      '10 zeroed failures, C self-test')
    print('PASS: all eight native C23 sanitizer runs completed')
    print('NOTE: sanitizers do not measure floating-point error or source-model validity')


if __name__ == '__main__':
    main()
