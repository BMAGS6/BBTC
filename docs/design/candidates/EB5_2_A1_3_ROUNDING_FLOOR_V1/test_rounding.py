#!/usr/bin/env python3
"""A1.3 self-tests for the independent decimal-to-binary rounding audit.

The tests do not import BBTC production code. The core tie tests exercise the
explicit nearest-even operation rather than accidentally using Python's float.
"""
from __future__ import annotations

import csv
from decimal import Decimal
from pathlib import Path

from analyze_rounding import (
    BASE, BinaryFormat, binary_floor_log2, calculate, formats,
    load_rows, round_to_binary,
)


def test_exact_binary_exponents() -> None:
    """Ensure correct binary exponent handling above and below powers of two."""
    examples = {
        '1': 0, '2': 1, '0.5': -1, '0.25': -2,
        '3': 1, '7.999': 2, '8': 3,
        '0.375': -2, '86000': 16,
    }
    for number, exponent in examples.items():
        assert binary_floor_log2(Decimal(number)) == exponent


def test_nearest_even_ties() -> None:
    """Test two ties that must round in opposite directions by parity."""
    synthetic = BinaryFormat('synthetic_3bit', 3, -100, 100)
    # At [1,2), 3-bit values are spaced 0.25. 1.125 ties 1.0 and 1.25
    # and must choose 1.0 (even significand); 1.375 ties 1.25 and 1.5
    # and must choose 1.5 (even significand).
    left, ulp_left = round_to_binary(Decimal('1.125'), synthetic)
    right, ulp_right = round_to_binary(Decimal('1.375'), synthetic)
    assert left == Decimal('1.0') and right == Decimal('1.5')
    assert ulp_left == Decimal('0.25') and ulp_right == Decimal('0.25')


def test_family_inventory() -> None:
    """The expected three families must be provided by the C-native profile."""
    profiles = formats()
    assert tuple(profiles) == ('float', 'double', 'long_double')
    for profile in profiles.values():
        assert profile.precision_bits > 2
        assert profile.min_normal_exponent < profile.max_normal_exponent


def test_actual_reference_budgets() -> None:
    """Every supported native input contributes one result per output field."""
    results = list(csv.DictReader(calculate().splitlines()))
    assert len(results) == 12
    counts = {'float': 134, 'double': 135, 'long_double': 135}
    for row in results:
        assert int(row['supported_vectors']) == counts[row['family']]
        assert Decimal('0') <= Decimal(row['max_rounding_error_ulp']) <= Decimal('0.5')
        assert Decimal(row['max_relative_rounding_error']) >= 0
        assert Decimal(row['smallest_positive_reference']) > 0
    assert (BASE / 'rounding_floor.csv').read_text(encoding='utf-8') == calculate()


def main() -> None:
    for fn in (
        test_exact_binary_exponents,
        test_nearest_even_ties,
        test_family_inventory,
        test_actual_reference_budgets,
    ):
        fn()
        print(f'PASS: {fn.__name__}')
    print('PASS: 4 rounding-audit test groups (NO BBTC implementation tested)')


if __name__ == '__main__':
    main()
