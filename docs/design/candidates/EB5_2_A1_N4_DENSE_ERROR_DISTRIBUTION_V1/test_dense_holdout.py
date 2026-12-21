#!/usr/bin/env python3
"""No-V3-output structural tests for independent A1-N4 second-seed research.

The structural tests validate the exact binary math, noncollision properties,
explicit input provenance, and deterministic ordered input catalogue. These
are not assertions that every atmosphere output is globally within tolerance.
"""
from __future__ import annotations

from collections import Counter
from decimal import Decimal
from fractions import Fraction

import run_dense_holdout as dense

# Locked only after independent author-side generation and review.
EXPECTED_CASE_COUNT = 5994
EXPECTED_CATALOG_SHA256 = "176a87355efd65d1764ad365bada760e8c4e815696873afe8a5136290f3e1edc"


def main() -> None:
    dense.verify_research_inputs()
    model, pilot = dense.get_pilot()
    cases = dense.make_cases(model, pilot)
    count = Counter((family, tag) for family, tag, _hex, z in cases)
    previous = pilot.prior_native_inputs()
    first = {(f, z) for f, _tag, _hex, z in pilot.make_cases(previous)}
    for family, (p, _size) in pilot.FAMILIES.items():
        assert count[family, "new_stratified"] == 8 * dense.FRESH_PER_BAND
        assert count[family, "new_near_cut"] == 6 * dense.NEAR_PER_TRANSITION
        for h in dense.BOUNDARIES:
            mathematical = Fraction(model.RADIUS_M * h, model.RADIUS_M - h)
            at = pilot.cutoff_above(h, p)
            before = pilot.neighbor(at, p, -1)
            assert before < mathematical <= at
            assert model.exact_layer(before) == dense.BOUNDARIES.index(h)
            assert model.exact_layer(at) == dense.BOUNDARIES.index(h) + 1
    assert len(cases) == len({(f, z) for f, _tag, _hex, z in cases})
    for family, tag, native_hex, z in cases:
        assert 0 <= z <= 86_000
        assert model.from_hex(native_hex) == z
        if tag.startswith("new_"):
            assert (family, z) not in previous
            assert (family, z) not in first
    assert dense.percentile_nearest_rank([Decimal(i) for i in (3, 1, 4, 2)], 50) == 2
    assert dense.percentile_nearest_rank([Decimal(i) for i in (3, 1, 4, 2)], 99) == 4
    digest = dense.catalog_sha256(cases)
    if EXPECTED_CASE_COUNT is not None:
        assert len(cases) == EXPECTED_CASE_COUNT, (len(cases), EXPECTED_CASE_COUNT)
    if EXPECTED_CATALOG_SHA256 is not None:
        assert digest == EXPECTED_CATALOG_SHA256, (digest, EXPECTED_CATALOG_SHA256)
    print(f"PASS: exact-native second-seed inventory; {len(cases)} unique cases")
    print(f"PASS: {3 * 8 * dense.FRESH_PER_BAND} fresh stratified values; "
          f"{3 * 6 * dense.NEAR_PER_TRANSITION} new near-cut values")
    print("PASS: novel cases exclude all previous stress and pilot input values")
    print("PASS: mathematical first-on-or-above classification for 18 transitions")
    print("PASS: native input encoding and nearest-rank percentile invariants")
    print(f"PASS: catalog_sha256={digest}")


if __name__ == "__main__":
    main()
