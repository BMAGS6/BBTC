#!/usr/bin/env python3
"""Structural and semantic audit for the EB5.2 A1.3 stage-attribution report.

This does not accept any numerical tolerance. It verifies trace coverage,
source-precision family separation, report completeness and integrity, and
expected narrow layer-selection differences at representable boundary inputs.
The report-generating script performs the stronger byte-for-byte comparison
of original and traced evaluator outputs on every instrumented C23 run.
"""

from __future__ import annotations

import csv
from collections import Counter
from decimal import Decimal
from pathlib import Path

HERE = Path(__file__).resolve().parent
STAGES = {'geopotential_altitude_m', 'base_temperature_k', 'base_pressure_pa',
          'molecular_temperature_k', 'weight_ratio', 'pressure_pa', 'density_kg_per_m3'}
FAMILIES = {'float', 'double', 'long_double'}
STRATEGIES = {'v1', 'boundary_bases'}
COMPILERS = {'gcc', 'clang'}
OPTIMIZATIONS = {'O0', 'O2'}


def load(name: str) -> list[dict[str, str]]:
    with (HERE / name).open(newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def main() -> None:
    stages = load('attribution_summary.csv')
    layers = load('layer_selection.csv')
    assert len(stages) == 168, len(stages)
    assert len(layers) == 24, len(layers)
    assert len({(r['strategy'], r['compiler'], r['optimization'], r['family'],
                 r['stage']) for r in stages}) == 168
    assert len({(r['strategy'], r['compiler'], r['optimization'], r['family'])
                for r in layers}) == 24
    for row in stages:
        assert row['strategy'] in STRATEGIES
        assert row['compiler'] in COMPILERS
        assert row['optimization'] in OPTIMIZATIONS
        assert row['family'] in FAMILIES
        assert row['stage'] in STAGES
        assert row['traced_output_matches_baseline'] == 'yes'
        assert 0 < int(row['samples']) <= 700
        assert Decimal(row['maximum_relative_error']).is_finite()
        assert Decimal(row['maximum_relative_error']) >= 0
        assert Decimal(row['maximum_ulp_error']).is_finite()
        assert Decimal(row['maximum_ulp_error']) >= 0
        assert row['worst_case'] and row['worst_hex_altitude']
    for row in layers:
        assert row['strategy'] in STRATEGIES
        assert row['compiler'] in COMPILERS
        assert row['optimization'] in OPTIMIZATIONS
        assert row['family'] in FAMILIES
        assert int(row['cases_tested']) == 698
        assert 0 <= int(row['layer_mismatches']) <= 12
        assert bool(row['first_mismatch_case']) == bool(int(row['layer_mismatches']))
    mismatch_counts = Counter((r['family'], int(r['layer_mismatches'])) for r in layers)
    assert set(mismatch_counts) == {('float', 3), ('double', 2), ('long_double', 1)}
    print('PASS: 168 stage summaries and 24 layer-selection summaries')
    print('PASS: 698 supported traced cases/family/build; full source-family coverage')
    print('PASS: near-boundary layer-selection discrepancies recorded separately')
    print('NOTE: no scientific or computational tolerance accepted')


if __name__ == '__main__':
    main()
