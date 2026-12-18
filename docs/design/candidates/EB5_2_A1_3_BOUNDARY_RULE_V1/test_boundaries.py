#!/usr/bin/env python3
"""Structural and exact-arithmetic tests of EB5.2 boundary decision evidence.

These tests validate the *scientific convention and generated evidence*. They
neither test a production BBTC public API nor set final numerical tolerances.
The independent decimal reference and the native C diagnostic are checked by
`analyze_boundaries.py --verify` before or alongside this test program.
"""
from __future__ import annotations

import csv
from collections import Counter
from fractions import Fraction
from pathlib import Path

from analyze_boundaries import (BASES, FAMILIES, HERE, R, decode_hex,
                                encode_hex, exact_layer, ulp)


def read_rows(name: str):
    """Load a generated reproducible CSV without implicit numeric demotion."""
    with (HERE / name).open(newline='', encoding='utf-8') as fp:
        return list(csv.DictReader(fp))


def test_exact_geometry():
    """Prove the rational inverse and monotonic geopotential layer relation."""
    for idx, h in enumerate(BASES, 1):
        z = Fraction(R * h, R - h)
        assert z > 0 and z < 86_000
        recovered_h = Fraction(R) * z / (R + z)
        assert recovered_h == h
        assert exact_layer(z) == idx
        assert exact_layer(z - Fraction(1, 10**25)) == idx - 1
        assert exact_layer(z + Fraction(1, 10**25)) == idx
    assert exact_layer(Fraction(0)) == 0
    assert exact_layer(Fraction(86_000)) == 6
    assert exact_layer(Fraction(-1, 2**147)) == -1
    assert exact_layer(Fraction(86_001)) == -1
    print('PASS: exact rational geopotential inverse and boundary inclusivity')


def test_binary_encoding():
    """Check reversible hexadecimal decoding without Python binary64."""
    examples = ('0x1.4p+10', '-0x1p-147', '0x0p+0',
                '0x8.c3cfc3f1184c903p+13', '0x1.fffffffffffp-20')
    for s in examples:
        assert decode_hex(encode_hex(decode_hex(s))) == decode_hex(s)
    print('PASS: exact full-mantissa C hexadecimal decoding and encoding')


def test_threshold_proofs():
    """Verify all 18 thresholds and their immediate representable predecessors."""
    rows = read_rows('boundary_thresholds.csv')
    assert len(rows) == len(FAMILIES) * len(BASES) == 18
    assert {(r['family'], int(r['geopotential_boundary_m'])) for r in rows} == {
        (family, h) for family in FAMILIES for h in BASES}
    for r in rows:
        family = r['family']
        h = int(r['geopotential_boundary_m'])
        bits = int(r['mantissa_bits'])
        z_exact = Fraction(int(r['geometric_numerator']),
                           int(r['geometric_denominator']))
        assert z_exact == Fraction(R * h, R - h)
        ceiling = decode_hex(r['first_native_geometric_hex_on_or_above'])
        predecessor = decode_hex(r['immediate_predecessor_hex'])
        assert predecessor < z_exact <= ceiling
        assert ceiling - predecessor == ulp(ceiling, bits)
        assert exact_layer(predecessor) == BASES.index(h)
        assert exact_layer(ceiling) == BASES.index(h) + 1
    print('PASS: 18 exact native transition thresholds (float/double/long double)')


def test_boundary_neighborhoods():
    """Check every boundary's seven native offsets and recorded disagreements."""
    rows = read_rows('boundary_cases.csv')
    thresholds = read_rows('boundary_thresholds.csv')
    assert len(rows) == 126
    offsets = (-4, -2, -1, 0, 1, 2, 4)
    groups = {}
    for r in rows:
        key = (r['family'], int(r['geopotential_boundary_m']))
        groups.setdefault(key, []).append(r)
        z = decode_hex(r['exact_hex_geometric_m'])
        assert int(r['ideal_layer']) == exact_layer(z)
        assert int(r['native_H_mismatch']) == (
            int(r['ideal_layer']) != int(r['native_H_layer']))
    assert len(groups) == 18
    mismatches = Counter(key for key, group in groups.items() for r in group
                         if r['native_H_mismatch'] == '1')
    for key, group in groups.items():
        assert tuple(int(r['offset_from_rounded_geometric_seed']) for r in group) == offsets
        assert all(decode_hex(a['exact_hex_geometric_m']) <
                   decode_hex(b['exact_hex_geometric_m'])
                   for a, b in zip(group, group[1:]))
    for r in thresholds:
        key = (r['family'], int(r['geopotential_boundary_m']))
        assert mismatches[key] == int(r['native_H_misclassifications_within_7_neighbors'])
    print('PASS: 126 near-transition native input classifications')


def test_stress_inventory():
    """Verify full-stress summaries are complete and reproducible across builds."""
    rows = read_rows('stress_layer_summary.csv')
    assert len(rows) == 12
    keys = [(r['compiler'], r['optimization'], r['family']) for r in rows]
    assert len(set(keys)) == 12
    assert {r['compiler'] for r in rows} == {'gcc', 'clang'}
    assert {r['optimization'] for r in rows} == {'O0', 'O2'}
    assert {r['family'] for r in rows} == set(FAMILIES)
    for r in rows:
        assert int(r['vectors']) == 3100
        assert int(r['supported_vectors']) == 3094
        assert int(r['native_H_mismatches']) >= 0
    # These counts are observational evidence from our x86 research profile;
    # on a different long-double ABI the report may legitimately differ.
    profile = {r['family']: int(r['mantissa_bits'])
               for r in read_rows('boundary_thresholds.csv')}
    if profile == {'float': 24, 'double': 53, 'long_double': 64}:
        for r in rows:
            assert int(r['native_H_mismatches']) == {
                'float': 3, 'double': 2, 'long_double': 1}[r['family']]
    print('PASS: 12 complete GCC/Clang stress-layer summaries')


if __name__ == '__main__':
    test_exact_geometry()
    test_binary_encoding()
    test_threshold_proofs()
    test_boundary_neighborhoods()
    test_stress_inventory()
    print('PASS: 5 boundary-decision structural and mathematical test groups')
