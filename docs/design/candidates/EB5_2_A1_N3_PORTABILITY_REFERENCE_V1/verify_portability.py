#!/usr/bin/env python3
"""A1-N3 independent exact-rational audit of the native C23 portability probe.

The C program derives the represented input's binary significand and compares
bounded integers. This Python module instead parses every printed hexadecimal
floating-point number as an exact fractions.Fraction and independently tests
all layer transitions against the source's integer-rational boundaries.

The reference CSV snapshots document ONE ABI (the build host). On a different
ABI, run --write to produce a new ABI-specific snapshot and review differences;
never call the old bytewise snapshot a universal portability requirement.
"""
from __future__ import annotations

import argparse
import csv
from fractions import Fraction
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent
RADIUS = 6_356_766
BOUNDARIES = (11_000, 20_000, 32_000, 47_000, 51_000, 71_000)
BUILDS = (("gcc", "O0"), ("gcc", "O2"), ("clang", "O0"), ("clang", "O2"))
FIELDS = {
    "abi_profiles.csv": ("compiler", "optimization", "family", "radix", "mantissa_bits", "storage_bytes", "min_exp", "max_exp", "rounding"),
    "thresholds.csv": ("compiler", "optimization", "family", "geopotential_boundary_m", "threshold_hex", "predecessor_hex"),
    "neighbor_cases.csv": ("compiler", "optimization", "family", "geopotential_boundary_m", "offset", "geometric_hex", "selected_layer"),
    "fma_witness.csv": ("compiler", "optimization", "family", "observed_hex"),
}


def hex_fraction(value: str) -> Fraction:
    """Decode C hexadecimal float text exactly without calling Python float."""
    sign = -1 if value.startswith("-") else 1
    stripped = value.lstrip("+-").lower()
    if not stripped.startswith("0x") or "p" not in stripped:
        raise ValueError(f"Not a finite C hexadecimal float: {value!r}")
    mantissa, exponent_text = stripped[2:].split("p", 1)
    exponent = int(exponent_text)
    integer, dot, fractional = mantissa.partition(".")
    digits = integer + (fractional if dot else "")
    numerator = int(digits, 16) * sign
    power = exponent - 4 * len(fractional)
    return Fraction(numerator * (1 << max(0, power)), 1 << max(0, -power))


def mathematical_layer(z: Fraction) -> int:
    return sum(z >= Fraction(RADIUS * h, RADIUS - h) for h in BOUNDARIES)


def compile_and_run(compiler: str, optimization: str, target_dir: Path) -> list[list[str]]:
    output = target_dir / f"native_{compiler}_{optimization}"
    command = [compiler, "-std=c2x", "-Wall", "-Wextra", "-Werror", "-pedantic",
               f"-{optimization}", str(ROOT / "portable_boundaries.c"), "-lm", "-o", str(output)]
    subprocess.run(command, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    result = subprocess.run([str(output)], check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if result.stderr:
        raise AssertionError(f"Unexpected diagnostic from {compiler} -{optimization}: {result.stderr}")
    return list(csv.reader(result.stdout.splitlines()))


def generate() -> dict[str, list[dict[str, str]]]:
    rows: dict[str, list[dict[str, str]]] = {name: [] for name in FIELDS}
    with tempfile.TemporaryDirectory(prefix="bbtc_n3_portability_") as tmp:
        for compiler, optimization in BUILDS:
            records = compile_and_run(compiler, optimization, Path(tmp))
            profiles: dict[str, int] = {}
            thresholds: dict[tuple[str, int], tuple[Fraction, Fraction]] = {}
            neighbors: dict[tuple[str, int], dict[int, Fraction]] = {}
            for record in records:
                kind, *rest = record
                if kind == "PROFILE":
                    if len(rest) != 7:
                        raise AssertionError(f"Invalid profile: {record}")
                    family, radix, mantissa, storage, min_exp, max_exp, rounding = rest
                    if family in profiles or radix != "2" or rounding != "nearest":
                        raise AssertionError(f"Unexpected profile: {record}")
                    mantissa_bits = int(mantissa)
                    if mantissa_bits > 192 or mantissa_bits < 2:
                        raise AssertionError("Unsupported significand size")
                    profiles[family] = mantissa_bits
                    rows["abi_profiles.csv"].append(dict(zip(FIELDS["abi_profiles.csv"],
                        (compiler, optimization, family, radix, mantissa, storage, min_exp, max_exp, rounding))))
                elif kind == "THRESHOLD":
                    if len(rest) != 4:
                        raise AssertionError(record)
                    family, boundary, ceiling, predecessor = rest
                    h = int(boundary)
                    if family not in profiles or h not in BOUNDARIES:
                        raise AssertionError(record)
                    q = Fraction(RADIUS * h, RADIUS - h)
                    t, previous = hex_fraction(ceiling), hex_fraction(predecessor)
                    if not (previous < q <= t and previous < t):
                        raise AssertionError(f"Incorrect exact transition: {record}")
                    key = (family, h)
                    if key in thresholds:
                        raise AssertionError(f"Duplicate threshold: {key}")
                    thresholds[key] = t, previous
                    rows["thresholds.csv"].append(dict(zip(FIELDS["thresholds.csv"],
                        (compiler, optimization, family, boundary, ceiling, predecessor))))
                elif kind == "CASE":
                    if len(rest) != 5:
                        raise AssertionError(record)
                    family, boundary, offset_text, native, selected_text = rest
                    h, offset, selected = int(boundary), int(offset_text), int(selected_text)
                    z = hex_fraction(native)
                    expected = mathematical_layer(z)
                    if expected != selected:
                        raise AssertionError(f"Exact rational classification mismatch: {record}; expected {expected}")
                    key = (family, h)
                    per_boundary = neighbors.setdefault(key, {})
                    if offset in per_boundary or offset not in (-2, -1, 0, 1, 2):
                        raise AssertionError(f"Duplicate/bad neighbor: {record}")
                    per_boundary[offset] = z
                    rows["neighbor_cases.csv"].append(dict(zip(FIELDS["neighbor_cases.csv"],
                        (compiler, optimization, family, boundary, offset_text, native, selected_text))))
                elif kind == "FMA":
                    if len(rest) != 2:
                        raise AssertionError(record)
                    family, native = rest
                    if family not in profiles:
                        raise AssertionError(f"No matching profile for {family}")
                    eps = Fraction(1, 1 << (profiles[family] - 1))
                    if hex_fraction(native) != -(eps * eps):
                        raise AssertionError(f"Native FMA witness differs from mathematical fused value: {record}")
                    rows["fma_witness.csv"].append(dict(zip(FIELDS["fma_witness.csv"],
                        (compiler, optimization, family, native))))
                else:
                    raise AssertionError(f"Unrecognized C probe output: {record}")
            if set(profiles) != {"float", "double", "long_double"}:
                raise AssertionError("Missing profile family")
            if len(thresholds) != 18 or len(neighbors) != 18:
                raise AssertionError("Missing transition cases")
            for key, points in neighbors.items():
                t, previous = thresholds[key]
                if set(points) != {-2, -1, 0, 1, 2}:
                    raise AssertionError(f"Neighbor gap: {key}")
                if not (points[-2] < points[-1] == previous < points[0] == t < points[1] < points[2]):
                    raise AssertionError(f"Nonconsecutive or inconsistent boundary neighbors: {key}")
            print(f"PASS: {compiler} -{optimization}: 3 native families; "
                  "18 exact rational transitions; 90 verified neighbor cases; 3 FMA witnesses")
    sizes = {name: len(rows[name]) for name in FIELDS}
    if sizes != {"abi_profiles.csv": 12, "thresholds.csv": 72,
                 "neighbor_cases.csv": 360, "fma_witness.csv": 12}:
        raise AssertionError(f"Unexpected evidence inventory: {sizes}")
    return rows


def contents(rows: dict[str, list[dict[str, str]]], name: str) -> str:
    import io
    data = io.StringIO(newline="")
    writer = csv.DictWriter(data, fieldnames=FIELDS[name], lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows[name])
    return data.getvalue()


def main() -> None:
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--verify", action="store_true", help="Reproduce expected host-specific CSVs byte-for-byte")
    mode.add_argument("--write", action="store_true", help="Replace CSVs with this ABI's generated results")
    args = parser.parse_args()
    rows = generate()
    for name in FIELDS:
        expected = contents(rows, name)
        path = ROOT / name
        if args.write:
            path.write_text(expected, encoding="utf-8")
        elif not path.exists() or path.read_text(encoding="utf-8") != expected:
            raise AssertionError(f"Host-specific report differs: {path}. Do not overwrite without ABI review.")
        print(f"PASS: {name}: {len(rows[name])} records; "
              + ("written" if args.write else "byte-for-byte reproducible"))
    print("NOTE: This verifies exact boundary classification on observed native ABIs; ")
    print("      it does NOT certify libm accuracy, every rounding mode, or production runtime cost.")


if __name__ == "__main__":
    main()
