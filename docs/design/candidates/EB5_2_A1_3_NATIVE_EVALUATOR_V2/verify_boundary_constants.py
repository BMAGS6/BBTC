#!/usr/bin/env python3
"""Independently regenerate the seven proposed native layer-base tables.

The source *equations*, nominal constants, and layer bases are from USSA76;
precomputed pressures are DERIVED values and are not claimed to be printed
in full precision in the historical standard. This reproducibility test uses
A1's Decimal science oracle, not any C-evaluator numerical outputs.

The oracle internally evaluates _layer_bases() in the caller's Decimal context.
We therefore set the precision to 70 digits explicitly (the reference
model's documented calculation precision) before computing each base state.
"""
from __future__ import annotations
import argparse
import importlib.util
import re
import sys
from decimal import localcontext
from pathlib import Path

BASE = Path(__file__).resolve().parent
ORACLE = BASE.parent / 'EB5_2_A1_ORACLE_V1' / 'generate_oracle.py'
FAMILIES = (('float', 'float', 'f'), ('double', 'double', ''),
            ('long_double', 'long double', 'L'))


def load_bases() -> tuple:
    if not ORACLE.is_file():
        raise RuntimeError(f'Missing independent A1 reference: {ORACLE}')
    spec = importlib.util.spec_from_file_location('eb52_v2_reference', ORACLE)
    if spec is None or spec.loader is None:
        raise RuntimeError('Unable to import scientific reference generator')
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    with localcontext() as ctx:
        ctx.prec = 70
        values = module._layer_bases()
    if len(values) != 7:
        raise RuntimeError('Unexpected independent geopotential layer base count')
    return values


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify', action='store_true', required=True)
    parser.parse_args()
    bases = load_bases()
    for family, c_type, suffix in FAMILIES:
        cfile = BASE / 'boundary_bases' / f'evaluator_{family}.c'
        contents = cfile.read_text(encoding='utf-8')
        for kind, column in (('temperature_k', 1), ('pressure_pa', 2)):
            # Match only the immutable candidate table, not the other arrays.
            pattern = (rf'    static const {re.escape(c_type)} '
                       rf'layer_base_{kind}\[7\] =\s*\{{([^}}]*)\}};')
            matches = re.findall(pattern, contents, flags=re.MULTILINE)
            if len(matches) != 1:
                raise RuntimeError(f'Missing/duplicate {family} {kind} table')
            current = [line.strip().rstrip(',') for line in matches[0].splitlines()
                       if line.strip()]
            expected = [format(base[column], '.42E') + suffix for base in bases]
            if current != expected:
                raise RuntimeError(f'Independent scientific coefficients changed: '
                                   f'{family} {kind}')
    print('PASS: 42 boundary coefficients regenerated from 70-digit A1 scientific equations')
    print('PASS: all three native-family literal sets and both physical quantities match')
    print('NOTE: coefficients are derived reference states, not source-published measurements')


if __name__ == '__main__':
    main()
