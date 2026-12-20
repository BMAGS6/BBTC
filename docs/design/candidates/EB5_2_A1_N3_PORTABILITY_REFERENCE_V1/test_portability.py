#!/usr/bin/env python3
"""Structural tests for independent A1-N3 native-format evidence snapshots."""
from __future__ import annotations

import csv
from collections import defaultdict
from fractions import Fraction
from pathlib import Path

from verify_portability import BOUNDARIES, ROOT, hex_fraction, mathematical_layer


def read(name: str) -> list[dict[str, str]]:
    with (ROOT / name).open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def test_profiles() -> dict[str, int]:
    profiles = read("abi_profiles.csv")
    assert len(profiles) == 12
    families: dict[str, int] = {}
    seen: set[tuple[str, str, str]] = set()
    for row in profiles:
        key = row["compiler"], row["optimization"], row["family"]
        assert key not in seen
        seen.add(key)
        assert row["radix"] == "2"
        assert row["rounding"] == "nearest"
        assert 2 <= int(row["mantissa_bits"]) <= 192
        assert int(row["storage_bytes"]) >= 1
        if row["family"] in families:
            assert int(row["mantissa_bits"]) == families[row["family"]]
        else:
            families[row["family"]] = int(row["mantissa_bits"])
    assert set(families) == {"float", "double", "long_double"}
    print("PASS: 12 supported native ABI/compiler/optimization profiles")
    return families


def test_thresholds_and_neighbors() -> None:
    threshold = read("thresholds.csv")
    neighbors = read("neighbor_cases.csv")
    assert len(threshold) == 72
    assert len(neighbors) == 360
    by_key: dict[tuple[str, str, str, int], tuple[Fraction, Fraction]] = {}
    for row in threshold:
        key = row["compiler"], row["optimization"], row["family"], int(row["geopotential_boundary_m"])
        assert key not in by_key
        assert key[3] in BOUNDARIES
        by_key[key] = (hex_fraction(row["threshold_hex"]), hex_fraction(row["predecessor_hex"]))
    neighborhood: dict[tuple[str, str, str, int], dict[int, Fraction]] = defaultdict(dict)
    for row in neighbors:
        key = row["compiler"], row["optimization"], row["family"], int(row["geopotential_boundary_m"])
        offset = int(row["offset"])
        z = hex_fraction(row["geometric_hex"])
        assert key in by_key
        assert offset not in neighborhood[key]
        assert int(row["selected_layer"]) == mathematical_layer(z)
        neighborhood[key][offset] = z
    assert set(neighborhood) == set(by_key)
    for key, vals in neighborhood.items():
        t, p = by_key[key]
        assert set(vals) == {-2, -1, 0, 1, 2}
        assert vals[-2] < vals[-1] == p < vals[0] == t < vals[1] < vals[2]
    # Each host ABI must give the same precise threshold with either compiler.
    by_family_boundary: dict[tuple[str, int], set[Fraction]] = defaultdict(set)
    for key, (t, _) in by_key.items():
        by_family_boundary[key[2], key[3]].add(t)
    assert len(by_family_boundary) == 18
    assert all(len(values) == 1 for values in by_family_boundary.values())
    print("PASS: 72 exact threshold records and 360 ordered near-boundary classifications")
    print("PASS: compiler/optimization threshold agreement on this ABI")


def test_fma(families: dict[str, int]) -> None:
    rows = read("fma_witness.csv")
    assert len(rows) == 12
    keys = set()
    for row in rows:
        key = (row["compiler"], row["optimization"], row["family"])
        assert key not in keys
        keys.add(key)
        epsilon = Fraction(1, 1 << (families[row["family"]] - 1))
        assert hex_fraction(row["observed_hex"]) == -(epsilon ** 2)
    print("PASS: 12 exact native FMA cancellation witnesses")


def test_earlier_rational_thresholds(families: dict[str, int]) -> None:
    """Optionally compare against the previous *committed* A1.3 audit in BBTC."""
    previous = ROOT.parent / "EB5_2_A1_3_BOUNDARY_RULE_V1" / "boundary_thresholds.csv"
    if not previous.exists():
        print("NOTE: historical A1.3 threshold CSV not present in standalone extraction")
        return
    snapshots = read("thresholds.csv")
    earlier = {}
    with previous.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            earlier[row["family"], int(row["geopotential_boundary_m"])] = row
    matched = 0
    for row in snapshots:
        key = row["family"], int(row["geopotential_boundary_m"])
        old = earlier.get(key)
        if old is None or int(old["mantissa_bits"]) != families[row["family"]]:
            continue
        assert hex_fraction(row["threshold_hex"]) == hex_fraction(old["first_native_geometric_hex_on_or_above"])
        matched += 1
    assert matched in (0, 24, 48, 72)  # all 4 builds per compatible native family
    print(f"PASS: {matched} comparisons with independently committed A1.3 thresholds")


def main() -> None:
    families = test_profiles()
    test_thresholds_and_neighbors()
    test_fma(families)
    test_earlier_rational_thresholds(families)
    print("PASS: four A1-N3 portability evidence test groups")
    print("NOTE: input/output atmosphere accuracy and other ABIs remain unqualified")


if __name__ == "__main__":
    main()
