#!/usr/bin/env python3
"""Structural and scientific-evidence tests for the EB5.2 A1.3 C23 V3 experiment.

Tests deliberately do NOT declare an accepted floating-point error budget.
They check reference-data completeness, round-trip source threshold agreement,
nonpositive/error-output protections, and the specific pressure defect that
motivated this experiment. Unsupported long-double formats are rejected by
C23 compile-time guards, not guessed or silently converted to binary64.
"""
from __future__ import annotations

import csv
import hashlib
import re
from collections import Counter
from decimal import Decimal
from fractions import Fraction
from pathlib import Path

HERE = Path(__file__).resolve().parent
BOUNDARY = HERE.parent / 'EB5_2_A1_3_BOUNDARY_RULE_V1' / 'boundary_thresholds.csv'
FAMILIES = ('float', 'double', 'long_double')
METHODS = ('threshold_only', 'threshold_fma')
COMPILERS = ('gcc', 'clang')
OPTIMIZATIONS = ('O0', 'O2')
QUANTITIES = ('temperature_k', 'absolute_pressure_pa',
              'air_density_kg_per_m3', 'speed_of_sound_m_per_s')


def read_csv(name):
    """Reject missing/empty evidence rather than silently skipping a test."""
    with (HERE / name).open(newline='', encoding='utf-8') as file:
        return list(csv.DictReader(file))


def check_source_thresholds():
    """Require exact byte-for-byte native-hex threshold literals from the rational audit.

    These already-proved hexadecimal values are a *format-specific research*
    result. Their match to source is necessary but not enough for portability.
    """
    with BOUNDARY.open(newline='', encoding='utf-8') as file:
        rows = list(csv.DictReader(file))
    assert len(rows) == 18
    for method in METHODS:
        for family in FAMILIES:
            source = (HERE / method / f'evaluator_{family}.c').read_text(encoding='utf-8')
            table = re.search(r'layer_geometric_ceiling_m\[6\]\s*=\s*\{(.*?)\};',
                              source, flags=re.DOTALL)
            assert table is not None, (method, family)
            expected = [row['first_native_geometric_hex_on_or_above'].lower()
                        for row in rows if row['family'] == family]
            actual = [entry.lower() for entry in re.findall(
                r'0x[0-9a-f.]+p[+-]?\d+', table.group(1), re.IGNORECASE)]
            assert actual == expected, (method, family, actual)
            assert 'static_assert' in source and 'FLT_RADIX == 2' in source
            assert 'if (geometric_altitude_m >= layer_geometric_ceiling_m[boundary])' in source
            native_fma = {'float': 'fmaf(', 'double': 'fma(',
                          'long_double': 'fmal('}[family]
            if method == 'threshold_fma':
                assert native_fma in source, (method, family)
                assert 'geopotential_altitude_m - layer_base_h_m' not in source
            else:
                assert native_fma not in source
                assert 'geopotential_altitude_m - layer_base_h_m' in source
    print('PASS: 36 exact source threshold values match the independent rational audit')


def check_summary():
    """Review every compiler/family/output combination and baseline provenance."""
    data = read_csv('accuracy_summary.csv')
    assert len(data) == 96
    keys = [tuple(r[k] for k in ('method', 'compiler', 'optimization',
                                  'family', 'quantity')) for r in data]
    assert len(set(keys)) == 96
    assert set(r['method'] for r in data) == set(METHODS)
    assert set(r['family'] for r in data) == set(FAMILIES)
    assert set(r['compiler'] for r in data) == set(COMPILERS)
    assert set(r['optimization'] for r in data) == set(OPTIMIZATIONS)
    assert set(r['quantity'] for r in data) == set(QUANTITIES)
    for row in data:
        assert int(row['supported_count']) > 3_000
        for column in ('maximum_relative_error', 'maximum_error_ulp',
                       'previous_fixed_base_max_ulp'):
            assert Decimal(row[column]).is_finite() and Decimal(row[column]) >= 0
        assert Decimal(row['maximum_relative_error']) < Decimal('0.001')
        assert row['worst_case_id'] and row['worst_altitude_hex']

    # Bounded observation, not a universal accuracy proof. The novel method
    # should improve max-error on the fixed stress set if it is to be advanced.
    for family in FAMILIES:
        old = max(Decimal(r['maximum_error_ulp']) for r in data
                  if r['method'] == 'threshold_only' and r['family'] == family)
        new = max(Decimal(r['maximum_error_ulp']) for r in data
                  if r['method'] == 'threshold_fma' and r['family'] == family)
        assert new < old, (family, old, new)
        print(f'OBSERVED: {family} maximum {old:.5f} -> {new:.5f} ULP')
    print('PASS: all 96 accuracy rows complete; improvements observed on this test set')


def check_pairwise():
    """Require exact 4, 4, 3, 4 family/output/configuration inventory."""
    rows = read_csv('fma_pairwise.csv')
    assert len(rows) == 48
    keys = [tuple(r[x] for x in ('compiler','optimization','family','quantity')) for r in rows]
    assert len(set(keys)) == len(keys)
    for row in rows:
        count = int(row['compared'])
        better, worse, same = (int(row[x]) for x in ('fma_better','fma_worse','equal_error'))
        assert count > 3_000 and better + worse + same == count
    print('PASS: 48 pointwise comparison rows account for every supported sample')


def check_continuity():
    """Flag artificial rising steps rather than tolerating a one-ULP increase."""
    rows = read_csv('boundary_continuity.csv')
    assert len(rows) == 144
    keys = [tuple(r[k] for k in ('method','compiler','optimization',
                                  'family','geopotential_boundary_m')) for r in rows]
    assert len(keys) == len(set(keys))
    defects = Counter()
    for row in rows:
        assert int(row['geopotential_boundary_m']) in (11_000,20_000,32_000,47_000,51_000,71_000)
        for quantity in ('pressure','density'):
            assert Decimal(row[f'{quantity}_jump_residual_ulp']).is_finite()
            assert Decimal(row[f'{quantity}_jump_residual_ulp']) >= 0
            assert row[f'{quantity}_before_hex'].startswith('0x')
            assert row[f'{quantity}_after_hex'].startswith('0x')
            flag = int(row[f'{quantity}_upward'])
            assert flag in (0,1)
            defects[(row['method'],quantity)] += flag
    for quantity in ('pressure','density'):
        assert defects[('threshold_fma',quantity)] == 0, defects
    # Confirm the historical trouble spot is captured by the control.
    rises = [r for r in rows if r['method']=='threshold_only'
             and r['family']=='double' and r['geopotential_boundary_m']=='11000'
             and r['pressure_upward']=='1']
    assert len(rises) == 4
    print('PASS: all 144 exact boundary pairs characterized')
    print('PASS: no pressure/density upward steps for FMA offset in tested configurations')
    print('PASS: threshold-only control reproduces 11 km double pressure defect')


def main():
    check_source_thresholds()
    check_summary()
    check_pairwise()
    check_continuity()
    print('PASS: four A1.3 corrected evaluator structural/physics-evidence test groups')
    print('NOTE: Neither scientific source precision nor global numerical tolerance is accepted')


if __name__ == '__main__':
    main()
