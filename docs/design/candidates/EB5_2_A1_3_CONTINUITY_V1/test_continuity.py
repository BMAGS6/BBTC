#!/usr/bin/env python3
"""Structural tests for reproducible EB5.2 numerical boundary-continuity evidence.

All assertions concern the completeness, physical sign classification, and
internal consistency of this research report. They do not grant acceptance to
an evaluator or impose a platform-independent ULP ceiling.
"""

from __future__ import annotations

import csv
from collections import Counter
from decimal import Decimal
from pathlib import Path

BASE = Path(__file__).resolve().parent
STRATEGIES = ('v1', 'log_ratio', 'boundary_bases')
COMPILERS = ('gcc', 'clang')
OPTIMIZATIONS = ('O0', 'O2')
FAMILIES = ('float', 'double', 'long_double')
BOUNDARIES = ('11000', '20000', '32000', '47000', '51000', '71000')
QUANTITIES = (
    'temperature_k', 'absolute_pressure_pa', 'air_density_kg_per_m3',
    'speed_of_sound_m_per_s',
)


def main() -> None:
    """Reject incomplete evidence and print any suspicious upward transitions."""
    with (BASE / 'continuity_summary.csv').open(newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    keys = [tuple(r[field] for field in (
        'strategy', 'compiler', 'optimization', 'family',
        'geopotential_boundary_m', 'quantity')) for r in rows]
    expected = {
        (s, c, o, f, b, q)
        for s in STRATEGIES for c in COMPILERS for o in OPTIMIZATIONS
        for f in FAMILIES for b in BOUNDARIES for q in QUANTITIES
    }
    assert len(rows) == 864, len(rows)
    assert len(set(keys)) == len(rows)
    assert set(keys) == expected
    print('PASS: all 864 strategy/compiler/family/boundary/quantity records are complete')

    increasing = Counter()
    for r in rows:
        assert r['nearby_case_count'] == '9'
        for field in (
            'max_pointwise_error_ulp', 'max_pointwise_relative_error',
            'transition_jump_residual_ulp',
            'transition_jump_residual_relative_to_boundary_value',
        ):
            value = Decimal(r[field])
            assert value.is_finite() and value >= 0, (r, field)
        assert r['pressure_or_density_increased_at_transition'] in ('0', '1')
        if r['pressure_or_density_increased_at_transition'] == '1':
            assert r['quantity'] in ('absolute_pressure_pa', 'air_density_kg_per_m3')
            key = (r['strategy'], r['family'], r['geopotential_boundary_m'], r['quantity'])
            increasing[key] += 1
    print('PASS: errors finite/nonnegative; upward-transition flags apply only to pressure/density')

    if increasing:
        print('REVIEW REQUIRED: observed upward pressure/density transitions (not automatic PASS):')
        for (strategy, family, boundary, quantity), count in sorted(increasing.items()):
            print(f'  {strategy} {family} H={boundary}m {quantity}: '
                  f'{count} compiler/optimization observations')
    else:
        print('OBSERVED: no upward pressure/density transitions in this boundary sample')
    print('NOTE: tests characterize continuity; they do not accept any algorithm or tolerance')


if __name__ == '__main__':
    main()
