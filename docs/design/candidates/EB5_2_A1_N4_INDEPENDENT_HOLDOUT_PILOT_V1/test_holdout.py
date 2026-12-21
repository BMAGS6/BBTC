#!/usr/bin/env python3
"""Pure-Python invariants for the A1-N4 independent holdout pilot.

Tests are intentionally separate from the C evaluator, the old V3 Python
oracle and earlier stress generators. The tests exercise the new *input*
quantizer and exact layer comparison, plus two published nominal endpoints.
Passing these tests makes the experiment reproducible but does not certify
110-digit Decimal transcendental results to a rigorous global error bound.
"""
from decimal import Decimal, localcontext
from fractions import Fraction
import hashlib

from independent_model import RADIUS_M, from_hex, reference
from run_holdout import (FAMILIES, SEED, binary_exponent, cutoff_above,
                         exact_native_hex, make_cases, neighbor,
                         prior_native_inputs, round_to_native, twice_power)

EXPECTED_CASE_DIGEST = "577f1e18e48dd3acb30cf7765e487227e3f90123025107454212bc53aae06d07"


def main() -> None:
    assert from_hex("0x0p+0") == 0
    assert from_hex("0x3p-1") == Fraction(3, 2)
    assert from_hex("-0x8p-3") == -1
    for p, _size in FAMILIES.values():
        epsilon = twice_power(1 - p)
        assert round_to_native(Fraction(1) + epsilon / 2, p) == 1
        assert round_to_native(Fraction(1) + epsilon * Fraction(3, 4), p) == 1 + epsilon
        assert neighbor(Fraction(1), p, -1) == 1 - epsilon / 2
        assert neighbor(Fraction(1), p, +1) == 1 + epsilon
        assert binary_exponent(Fraction(1, 2)) == -1
        assert binary_exponent(Fraction(1)) == 0
        assert binary_exponent(Fraction(86_000)) == 16
        for h in (11_000, 20_000, 32_000, 47_000, 51_000, 71_000):
            mathematical_cut = Fraction(RADIUS_M * h, RADIUS_M - h)
            at = cutoff_above(h, p)
            before = neighbor(at, p, -1)
            assert before < mathematical_cut <= at
            assert from_hex(exact_native_hex(at)) == at
            assert from_hex(exact_native_hex(before)) == before

    layer0, sea = reference(Fraction(0))
    assert layer0 == 0
    assert sea[0] == Decimal("288.15")
    assert sea[1] == Decimal("101325")
    at_86, upper = reference(Fraction(86_000))
    assert at_86 == 6
    with localcontext() as ctx:
        ctx.prec = 80
        # Compare against previously published *rounded source reconstruction*
        # only as an independent sanity check, NOT as the holdout oracle.
        assert abs(upper[0] - Decimal("186.867204082790")) < Decimal("1e-11")
        assert abs(upper[1] - Decimal("0.373380461831058")) < Decimal("1e-13")
        assert abs(upper[2] - Decimal("6.95782378133248e-6")) < Decimal("1e-17")

    old = prior_native_inputs()
    cases = make_cases(old)
    randomized = [x for x in cases if x[1] == "new_random_holdout"]
    assert len(cases) == 1728
    assert len(randomized) == 1440
    assert len({(fam, z) for fam, _, _, z in cases}) == len(cases)
    assert all((fam, z) not in old for fam, _, _, z in randomized)
    digest = hashlib.sha256("".join(f"{a}|{b}|{c}\n" for a, b, c, _ in cases)
                            .encode("ascii")).hexdigest()
    assert digest == EXPECTED_CASE_DIGEST, (digest, EXPECTED_CASE_DIGEST)
    print("PASS: exact binary input parser, p-bit ties-to-even and binade neighbors")
    print("PASS: all 18 exact geometric cutoffs in three native families")
    print("PASS: independent sea-level and approved six-decimal 86-km endpoint")
    print("PASS: 1,728 fixed cases; 1,440 novel randomized inputs; catalog fingerprint")
    print("NOTE: historical stress data used only to EXCLUDE collisions, never for output answers")


if __name__ == "__main__":
    main()
