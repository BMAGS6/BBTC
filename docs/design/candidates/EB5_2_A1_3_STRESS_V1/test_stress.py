#!/usr/bin/env python3
"""Structural and scientific-consistency tests for the expanded A1.3 stress set.

This test program checks schema, uniqueness, full family/neighbor coverage,
positive physics fields, exact domain classification, and complete benchmark
statistics. It DOES NOT judge production-grade floating-point error limits;
only the separately reviewed acceptance contract can establish those limits.

Tests consume already generated evidence and do not rewrite it, perform
network calls, access production BBTC code, or require a test framework.
"""

from __future__ import annotations

import csv
import importlib.util
import sys
from collections import Counter, defaultdict
from decimal import Decimal
from pathlib import Path

BASE = Path(__file__).resolve().parent
FAMILIES = ('float', 'double', 'long_double')
OFFSETS = ('-4', '-1', '0', '1', '4')
VARIANTS = ('v1', 'log_ratio', 'boundary_bases')
COMPILERS = ('gcc', 'clang')
OPTIMIZATIONS = ('O0', 'O2')
QUANTITIES = ('temperature_k', 'absolute_pressure_pa',
              'air_density_kg_per_m3', 'speed_of_sound_m_per_s')


def read_csv(filename: str) -> list[dict[str, str]]:
    """Read generated evidence using UTF-8 and explicit CSV field names."""
    path = BASE / filename
    with path.open(newline='', encoding='utf-8') as handle:
        return list(csv.DictReader(handle))


def decoder():
    """Reuse the existing A1 exact-binary decoder, not Python float.fromhex."""
    target = BASE.parent / 'EB5_2_A1_NATIVE_PRECISION_V1' / 'run_native_precision.py'
    spec = importlib.util.spec_from_file_location('eb52_stress_test_decoder', target)
    if spec is None or spec.loader is None:
        raise RuntimeError('Missing source-verified native altitude decoder')
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module.exact_decimal_from_hex


def test_reference_inventory() -> None:
    """Confirm that all designed anchor categories and offsets were emitted."""
    rows = read_csv('stress_reference.csv')
    assert len(rows) == 9_300
    anchors = {row['case_id'] for row in rows}
    assert len(anchors) == 620
    expected_kinds = {
        'geometric_grid': 345, 'deterministic_interior': 256,
        'geopotential_boundary': 6, 'molecular_weight_knot': 13,
    }
    for kind, expected_anchors in expected_kinds.items():
        assert len({row['case_id'] for row in rows if row['kind'] == kind}) == expected_anchors
    expected = {(name, family, offset)
                for name in anchors for family in FAMILIES for offset in OFFSETS}
    assert {(row['case_id'], row['family'], row['offset']) for row in rows} == expected
    assert len({row['case_id'] for row in rows if row['kind'] not in expected_kinds}) == 0
    print('PASS: test_reference_inventory')


def test_exact_binary_domain_and_neighbor_order() -> None:
    """Verify exact native hex values, domain classification, and neighbor order."""
    exact_from_hex = decoder()
    rows = read_csv('stress_reference.csv')
    groups = defaultdict(dict)
    domains = Counter()
    for row in rows:
        altitude = exact_from_hex(row['exact_hex_altitude_m'])
        supported = Decimal(0) <= altitude <= Decimal(86_000)
        expected_domain = 'supported' if supported else 'outside_domain'
        assert row['domain'] == expected_domain
        domains[expected_domain] += 1
        groups[(row['case_id'], row['family'])][row['offset']] = altitude
        if supported:
            assert row['layer_index'].isdigit()
            assert 0 <= int(row['layer_index']) <= 6
            for field in ('kinetic_temperature_k', 'absolute_pressure_pa',
                          'air_density_kg_per_m3', 'formal_speed_of_sound_m_per_s'):
                assert Decimal(row[field]) > 0
        else:
            assert row['layer_index'] == ''
            assert all(row[field] == '' for field in (
                'kinetic_temperature_k', 'absolute_pressure_pa',
                'air_density_kg_per_m3', 'formal_speed_of_sound_m_per_s'))
    assert domains['supported'] == 9_282
    assert domains['outside_domain'] == 18
    for group in groups.values():
        assert all(group[a] < group[b] for a, b in zip(OFFSETS, OFFSETS[1:]))
    print('PASS: test_exact_binary_domain_and_neighbor_order')


def test_summary_and_pointwise_completeness() -> None:
    """Confirm every compiler/strategy/family/quantity has complete evidence."""
    summary = read_csv('stress_summary.csv')
    pairwise = read_csv('stress_pairwise.csv')
    references = read_csv('stress_reference.csv')
    supported = Counter(row['family'] for row in references
                        if row['domain'] == 'supported')
    assert len(summary) == 144 and len(pairwise) == 96
    expected_summary = {(strategy, compiler, opt, family, quantity)
                        for strategy in VARIANTS for compiler in COMPILERS
                        for opt in OPTIMIZATIONS for family in FAMILIES
                        for quantity in QUANTITIES}
    assert {(r['strategy'], r['compiler'], r['optimization'], r['family'], r['quantity'])
            for r in summary} == expected_summary
    for row in summary:
        assert int(row['supported_count']) == supported[row['family']]
        for field in ('maximum_relative_error', 'maximum_error_ulp',
                      'maximum_absolute_error'):
            assert Decimal(row[field]).is_finite()
            assert Decimal(row[field]) >= 0
        assert row['worst_case_id'] and row['worst_offset'] in OFFSETS
    expected_pairwise = {(strategy, compiler, opt, family, quantity)
                         for strategy in VARIANTS[1:] for compiler in COMPILERS
                         for opt in OPTIMIZATIONS for family in FAMILIES
                         for quantity in QUANTITIES}
    assert {(r['variant'], r['compiler'], r['optimization'], r['family'], r['quantity'])
            for r in pairwise} == expected_pairwise
    for row in pairwise:
        total = sum(int(row[field]) for field in
                    ('variant_better', 'variant_worse', 'equal_error'))
        assert total == int(row['tested']) == supported[row['family']]
    print('PASS: test_summary_and_pointwise_completeness')


def main() -> None:
    test_reference_inventory()
    test_exact_binary_domain_and_neighbor_order()
    test_summary_and_pointwise_completeness()
    print('PASS: all three expanded-stress structural test groups')
    print('NOTE: These tests establish test-set consistency, NOT accepted error tolerances')


if __name__ == '__main__':
    main()
