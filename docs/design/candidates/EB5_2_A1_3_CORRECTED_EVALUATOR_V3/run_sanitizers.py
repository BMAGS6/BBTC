#!/usr/bin/env python3
"""Run all verified C23 corrected-evaluator inputs under both sanitizer families.

Build independently with GCC/Clang and AddressSanitizer/UndefinedBehaviorSanitizer
for both the threshold-only and FMA-offset research variants (eight builds).
Each executable must pass its own C self-test, retain the native ABI profile,
and produce 9,300 status/output lines from the historical stress dataset.

Sanitizers are memory/UB checks, NOT numerical accuracy or correctness proofs.
The exact floating-point reference comparisons are performed separately in
benchmark_corrected.py, using the same inputs and source integrity manifest.
Executables are built in temporary directories; no file in BBTC is modified.
"""
from __future__ import annotations

import csv
import hashlib
import importlib.util
import os
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get('A13_BASELINE_ROOT', str(HERE.parent)))
STRESS = ROOT / 'EB5_2_A1_3_STRESS_V1'
NATIVE = ROOT / 'EB5_2_A1_NATIVE_PRECISION_V1'
FAMILIES = ('float','double','long_double')
METHODS = ('threshold_only','threshold_fma')
COMPILERS = ('gcc','clang')
SANITIZERS = ('address','undefined')


def read_helpers():
    spec = importlib.util.spec_from_file_location('eb52_v3_stress_san', STRESS/'benchmark_stress.py')
    if spec is None or spec.loader is None:
        raise RuntimeError('Missing verified stress helper')
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def main():
    helpers=read_helpers()
    # The input evidence must be exactly the archived 9,300-case reference.
    digest=hashlib.sha256((STRESS/'stress_reference.csv').read_bytes()).hexdigest()
    if digest != '25209ef7dbbefae1c0c7e63b02c9b2ad58f0b4b6e4f18bd133b6facc2c06dfa5':
        raise RuntimeError('Unexpected stress input dataset')
    with (STRESS/'stress_reference.csv').open(newline='',encoding='utf-8') as f:
        cases=list(csv.DictReader(f))
    assert len(cases)==9_300
    requests=''.join(f"{r['family']}\t{r['exact_hex_altitude_m']}\n" for r in cases)
    profile=helpers.native_profile()
    for method in METHODS:
        for compiler in COMPILERS:
            for sanitizer in SANITIZERS:
                with TemporaryDirectory(prefix='eb52_v3_sanitizer_') as tmp:
                    output=str(Path(tmp)/'driver')
                    flags=[compiler,'-std=c23','-O1','-g','-Wall','-Wextra','-Wpedantic','-Werror',
                           '-fno-fast-math','-ffp-contract=off','-fno-omit-frame-pointer',
                           '-fsanitize='+sanitizer,'-I',str(HERE),
                           str(HERE/'evaluator_driver.c'),
                           *(str(HERE/method/f'evaluator_{f}.c') for f in FAMILIES),'-lm','-o',output]
                    helpers.invoke_checked(flags)
                    helpers.invoke_checked([output,'--selftest'])
                    fp_profile={}
                    for line in helpers.invoke_checked([output,'--profile']).splitlines():
                        fields=line.split(',')
                        fp_profile[fields[0]]=tuple(map(int,fields[1:]))
                    if fp_profile!=profile:
                        raise RuntimeError('Sanitizer-built native floating ABI mismatch')
                    responses=helpers.invoke_checked([output],requests).splitlines()
                if len(responses)!=len(cases):
                    raise RuntimeError('Truncated sanitizer output')
                supported=failures=0
                for case,line in zip(cases,responses,strict=True):
                    parts=line.split('\t')
                    if len(parts)!=5:
                        raise RuntimeError('Malformed sanitizer C output')
                    inside=case['domain']=='supported'
                    if parts[0]!=('0' if inside else '3'):
                        raise RuntimeError('Incorrect sanitizer-built C status')
                    if inside:
                        supported+=1
                    else:
                        failures+=1
                        if not all(s == '0x0p+0' for s in parts[1:]):
                            raise RuntimeError('Failure output not exactly zero')
                if supported!=9_282 or failures!=18:
                    raise RuntimeError('Unexpected domain/stress inventory')
                print(f'PASS: {method} {compiler} {sanitizer}: 9300 statuses; '
                      f'{supported} positive supported states, {failures} exact-zero failures')
    print('PASS: all eight A1.3 corrected-evaluator C23 sanitizer configurations')
    print('NOTE: Sanitizer results do not establish scientific error tolerance')


if __name__=='__main__':
    main()
