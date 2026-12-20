#!/usr/bin/env python3
"""Independently qualify GCC __float128+libquadmath arithmetic at A1 layer cuts.

Strict GCC C23 builds run in a disposable directory. Actual values are passed
from native quadmath %Qa to Fraction; no Python float or native double is used
in any reference comparison. Does not qualify long double as binary128.
"""
from __future__ import annotations

from fractions import Fraction
import hashlib
import os
from pathlib import Path
import re
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
SOURCE = HERE / "aux_binary128.c"
REFERENCE = HERE.parent / "EB5_2_A1_N3_PORTABILITY_REFERENCE_V1" / "portable_boundaries.c"
REFERENCE_SHA = "efb9d840501c88dbf912041f74d3ab5197985fecd08e63f1716740b00580fc78"
HEX = re.compile(r"^([+-]?)0x([0-9a-f]+)(?:\.([0-9a-f]*))?p([+-]?\d+)$", re.I)
HEIGHTS = (11_000, 20_000, 32_000, 47_000, 51_000, 71_000)
R = 6_356_766
SAMPLES = 1_024

if not __debug__:
    raise RuntimeError("Scientific reference must not run with Python -O")


def fraction_from_native_hex(text: str) -> Fraction:
    match = HEX.fullmatch(text)
    if not match:
        raise ValueError(f"Invalid hexadecimal binary128 representation {text!r}")
    sign, whole, digits, exponent = match.groups()
    digits = digits or ""
    numerator = int(whole + digits, 16)
    value = Fraction(numerator, 16 ** len(digits))
    power = int(exponent)
    value = value * (1 << power) if power >= 0 else value / (1 << -power)
    return -value if sign == "-" else value


def expected_layer(z: Fraction) -> int:
    if not Fraction(0) <= z <= Fraction(86_000):
        raise AssertionError(f"Outside A1 domain: {z}")
    return sum((R - h) * z >= R * h for h in HEIGHTS)


def validate(raw: str) -> None:
    rows = [line.split(",") for line in raw.splitlines()]
    assert len(rows) == 1 + 6 + 30 + SAMPLES + 1 + 1, "Unexpected report inventory"
    assert rows[0] == ["PROFILE", "113", "16", "nearest", "auxiliary___float128_libquadmath"]
    assert rows[-1] == ["STATUS", "PASS"]

    thresholds: dict[int, tuple[Fraction, Fraction]] = {}
    neighbors: dict[tuple[int, int], Fraction] = {}
    samples: set[int] = set()
    fmas = []

    for row in rows[1:-1]:
        kind = row[0]
        if kind == "THRESHOLD":
            assert len(row) == 4
            h = int(row[1]); assert h in HEIGHTS and h not in thresholds
            at = fraction_from_native_hex(row[2]); before = fraction_from_native_hex(row[3])
            exact = Fraction(R * h, R - h)
            assert before < exact <= at, (h, before, exact, at)
            thresholds[h] = (before, at)
        elif kind == "NEIGHBOR":
            assert len(row) == 5
            h, offset = int(row[1]), int(row[2])
            assert h in HEIGHTS and offset in (-2, -1, 0, 1, 2)
            assert (h, offset) not in neighbors
            z = fraction_from_native_hex(row[3])
            layer = int(row[4])
            assert layer == expected_layer(z), (h, offset, layer)
            neighbors[h, offset] = z
        elif kind == "SAMPLE":
            assert len(row) == 4
            i = int(row[1])
            assert 0 <= i < SAMPLES and i not in samples
            z = fraction_from_native_hex(row[2]); layer = int(row[3])
            assert expected_layer(z) == layer, (i, z, layer)
            samples.add(i)
        elif kind == "FMA":
            assert len(row) == 2
            fmas.append(fraction_from_native_hex(row[1]))
        else:
            raise AssertionError(f"Unexpected output type: {row}")

    assert set(thresholds) == set(HEIGHTS)
    assert len(neighbors) == len(HEIGHTS) * 5
    assert len(samples) == SAMPLES
    assert fmas == [-Fraction(1, 1 << 224)], fmas

    for h in HEIGHTS:
        before, at = thresholds[h]
        assert neighbors[h, -1] == before
        assert neighbors[h, 0] == at
        assert all(neighbors[h, o] < neighbors[h, o + 1]
                   for o in (-2, -1, 0, 1)), f"Incorrect neighbor ordering at {h}"


def execute(command: list[str], env: dict[str, str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(command, text=True, stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, timeout=45, env=env)


def main() -> None:
    sha = hashlib.sha256(REFERENCE.read_bytes()).hexdigest()
    if sha != REFERENCE_SHA:
        raise RuntimeError(f"Published exact classifier source SHA-256 mismatch: {sha}")

    env = {**os.environ, "LC_ALL": "C", "PYTHONDONTWRITEBYTECODE": "1"}
    configurations = [
        ("O0", ["-O0"]),
        ("O2", ["-O2"]),
        ("undefined", ["-O1", "-g", "-fsanitize=undefined", "-fno-omit-frame-pointer"]),
        ("address", ["-O1", "-g", "-fsanitize=address", "-fno-omit-frame-pointer"]),
    ]

    with tempfile.TemporaryDirectory(prefix="bbtc_a1_n3_quad128_") as directory:
        temp = Path(directory)
        rejection = execute(
            ["gcc", "-std=c23", "-O2", "-ffast-math", "-c", str(SOURCE),
             "-o", str(temp / "fastmath.o")], env)
        if rejection.returncode == 0 or "forbids -ffast-math" not in rejection.stderr:
            raise RuntimeError("GCC -ffast-math was not rejected by immutable reference")

        results = []
        for name, flags in configurations:
            exe = temp / name
            cmd = ["gcc", "-std=c23", *flags, "-Wall", "-Wextra", "-Werror",
                   "-pedantic", str(SOURCE), "-lquadmath", "-lm", "-o", str(exe)]
            build = execute(cmd, env)
            if build.returncode != 0:
                raise RuntimeError(
                    f"{name}: compilation failed: verify GCC libquadmath development support\n"
                    + build.stderr[-4000:]
                )
            run = execute([str(exe)], env)
            if run.returncode != 0:
                raise RuntimeError(f"{name}: native auxiliary probe failed\n{run.stderr[-4000:]}")
            validate(run.stdout)
            results.append((name, hashlib.sha256(run.stdout.encode()).hexdigest()))
            print(f"PASS: GCC {name}: 113-bit binary128; 6 exact cutoffs; "
                  f"30 neighbors; {SAMPLES} independent rational cases; native fused witness")

        hashes = {r[1] for r in results}
        if len(hashes) != 1:
            raise RuntimeError(f"Different exact binary128 evidence between builds: {results}")

    print("PASS: GCC O0/O2 and ASan/UBSan report identical exact native values")
    print("PASS: immutable A1-N3 exact-reference source fingerprint")
    print("NOTE: __float128/libquadmath auxiliary arithmetic only; C long double binary128 ABI NOT qualified")
    print("NOTE: no thermodynamic accuracy, production libm error bounds, or API change asserted")


if __name__ == "__main__":
    main()
