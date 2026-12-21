#!/usr/bin/env python3
"""Structural tests for the versioned A1-N4 oracle-precision research."""
from __future__ import annotations

from decimal import Decimal, localcontext
from fractions import Fraction

import run_convergence as research


def test_inputs_and_transition_ownership():
    pilot = research.load_published_oracle()
    cases = research.target_cases(pilot)
    assert len(cases) == 89  # Frozen V1 union: witnesses, thresholds, knots, domain
    assert len({(family, z) for family, z, _ in cases}) == len(cases)
    assert len(research.WITNESSES) == 12
    assert len({(f, q) for f, q, _ in research.WITNESSES}) == 12
    for family, z, label in cases:
        assert 0 <= z <= 86_000
        assert 0 <= research.exact_layer(z) <= 6
        assert research.exact_layer(z) == pilot.exact_layer(z)
        assert family in research.FAMILIES
        assert label
    for family, p in research.FAMILIES.items():
        for h in research.BOUNDARIES:
            lo, hi = research.native_ceil(Fraction(research.RADIUS * h, research.RADIUS - h), p)
            assert research.exact_layer(lo) + 1 == research.exact_layer(hi)
    print(f"PASS: {len(cases)} exact native cases, boundary ownership, and pilot consistency")


def test_known_nominal_points():
    for precision in research.PRECISIONS:
        layer, vals = research.evaluate(Fraction(0), precision)
        assert layer == 0
        assert vals[0] == Decimal("288.15")
        assert vals[1] == Decimal("101325")
        assert abs(vals[2] - Decimal("1.225")) < Decimal("0.00001")
        assert abs(vals[3] - Decimal("340.294")) < Decimal("0.01")
        layer, vals = research.evaluate(Fraction(86_000), precision)
        assert layer == 6
        assert all(v > 0 for v in vals)
    assert research.MASS_RATIOS[-1] == "0.999579"
    print("PASS: nominal sea-level exact values and direct-A1 86 km endpoint")


def test_precision_stability():
    pilot = research.load_published_oracle()
    cases = research.target_cases(pilot)
    with localcontext() as ctx:
        ctx.prec = 250
        max_relative = Decimal(0)
        max_pilot = Decimal(0)
        for family, z, _ in cases:
            layer110, v110 = research.evaluate(z, 110)
            layer220, v220 = research.evaluate(z, 220)
            pilot_layer, vp = pilot.reference(z)
            assert layer110 == layer220 == pilot_layer
            for a, b, old in zip(v110, v220, vp, strict=True):
                max_relative = max(max_relative, abs(a - b) / b)
                max_pilot = max(max_pilot, abs(old - b) / b)
                assert research.output_ulp(b, research.FAMILIES[family]) > 0
        assert max_relative <= research.REFERENCE_CONVERGENCE_RELATIVE_SCREEN
        assert max_pilot <= research.REFERENCE_CONVERGENCE_RELATIVE_SCREEN
    print(f"PASS: 110 vs 220 digits, parameterized={max_relative:.3E}, "
          f"published={max_pilot:.3E}")


if __name__ == "__main__":
    test_inputs_and_transition_ownership()
    test_known_nominal_points()
    test_precision_stability()
    print("===== A1-N4 ORACLE PRECISION STRUCTURAL TESTS PASS =====")
