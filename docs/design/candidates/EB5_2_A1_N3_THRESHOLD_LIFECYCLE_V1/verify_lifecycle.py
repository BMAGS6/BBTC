#!/usr/bin/env python3
"""Check A1-N3 transactional table lifecycle against independent rationals.

Runs strict GCC/Clang C23 builds, checks the SHA256 of the immutable reference,
uses exact Fraction arithmetic to verify all emitted cutoffs, and exercises
ASan/UBSan. No repository files are modified; all executables are temporary.
"""
from __future__ import annotations

import csv
from fractions import Fraction
import hashlib
import os
from pathlib import Path
import re
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
REFERENCE = HERE.parent / "EB5_2_A1_N3_PORTABILITY_REFERENCE_V1"
EXPECTED_REFERENCE_SHA = "efb9d840501c88dbf912041f74d3ab5197985fecd08e63f1716740b00580fc78"
EARTH_RADIUS = 6_356_766
BOUNDARIES = (11_000, 20_000, 32_000, 47_000, 51_000, 71_000)
FAMILIES = ("float", "double", "long_double")
HEX_PATTERN = re.compile(r"^([+-]?)0x([0-9a-f]+)(?:\.([0-9a-f]*))?p([+-]?\d+)$", re.I)

if not __debug__:
    raise RuntimeError("Do not run scientific verification with Python optimization")


def exact_hex(value: str) -> Fraction:
    match = HEX_PATTERN.fullmatch(value)
    if match is None:
        raise ValueError(f"Invalid native hexadecimal value: {value!r}")
    sign, whole, fractional, power = match.groups()
    digits = fractional or ""
    significand = Fraction(int(whole + digits, 16), 16 ** len(digits))
    shift = int(power)
    if shift >= 0:
        significand *= 1 << shift
    else:
        significand /= 1 << -shift
    return -significand if sign == "-" else significand


def reference_profiles() -> dict[tuple[str, str, str], dict[str, str]]:
    with (REFERENCE / "abi_profiles.csv").open(newline="", encoding="utf-8") as file:
        return {(r["compiler"], r["optimization"], r["family"]): r
                for r in csv.DictReader(file)}


def reference_thresholds() -> dict[tuple[str, str, str, int], dict[str, str]]:
    with (REFERENCE / "thresholds.csv").open(newline="", encoding="utf-8") as file:
        return {(r["compiler"], r["optimization"], r["family"],
                 int(r["geopotential_boundary_m"])): r
                for r in csv.DictReader(file)}


def validate(output: str, compiler: str, opt: str, profiles: dict,
             thresholds: dict) -> None:
    records = [s.split(",") for s in output.splitlines()]
    cutoffs = [r for r in records if r[0] == "CUTOFF"]
    passes = [r for r in records if r[0] == "PASS"]
    notes = [r for r in records if r[0] == "NOTE"]
    assert len(cutoffs) == 18, f"Expected 18 cutoffs, got {len(cutoffs)}"
    assert len(passes) == 4, passes
    assert len(notes) == 1, notes
    assert len(records) == 23, "Unexpected lines in output"

    seen: set[tuple[str, int]] = set()
    for record in cutoffs:
        assert len(record) == 4, record
        _, family, height, native_hex = record
        h = int(height)
        assert family in FAMILIES and h in BOUNDARIES
        assert (family, h) not in seen
        seen.add((family, h))
        exact_cut = Fraction(EARTH_RADIUS * h, EARTH_RADIUS - h)
        actual = exact_hex(native_hex)
        assert actual >= exact_cut
        old = thresholds.get((compiler, opt, family, h))
        profile = profiles.get((compiler, opt, family))
        new = [r for r in passes if r[1] == family]
        assert len(new) == 1
        _, _, bits, size, transitions, cases, threads = new[0]
        assert int(bits) in (24, 53, 64, 113) and int(size) > 0
        assert (transitions, cases, threads) == ("6", "2048", "4")
        if old is not None and profile is not None and (
            profile["radix"] == "2" and profile["mantissa_bits"] == bits and
            profile["storage_bytes"] == size
        ):
            assert actual == exact_hex(old["threshold_hex"]), (
                "Previously committed cutoff differs", compiler, opt, family, h)
    assert len(seen) == 18
    assert sorted(r[1] for r in passes[:3]) == sorted(FAMILIES)
    assert passes[3] == ["PASS", "fenv",
                         "non-nearest initialization and evaluation rejected"]


def run(cmd: list[str], *, env: dict[str, str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, env=env, check=True, text=True,
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE)


def main() -> None:
    actual_sha = hashlib.sha256((REFERENCE / "portable_boundaries.c").read_bytes()).hexdigest()
    if actual_sha != EXPECTED_REFERENCE_SHA:
        raise RuntimeError("Published exact-boundary source differs from checkpoint")

    profiles = reference_profiles()
    thresholds = reference_thresholds()
    env = {**os.environ, "LC_ALL": "C", "PYTHONDONTWRITEBYTECODE": "1"}
    with tempfile.TemporaryDirectory(prefix="bbtc_a1_n3_lifecycle_") as tmp:
        temporary = Path(tmp)
        for compiler in ("gcc", "clang"):
            rejected = subprocess.run(
                [compiler, "-std=c23", "-O2", "-ffast-math", "-c",
                 str(HERE / "threshold_lifecycle.c"), "-o", str(temporary / "fast.o")],
                env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            if rejected.returncode == 0 or "forbids -ffast-math" not in rejected.stderr:
                raise RuntimeError(f"{compiler}: fast-math was not rejected")

            for opt in ("O0", "O2"):
                executable = temporary / f"{compiler}_{opt}"
                build = [compiler, "-std=c23", f"-{opt}", "-Wall", "-Wextra",
                         "-Werror", "-pedantic", "-pthread",
                         str(HERE / "threshold_lifecycle.c"), "-lm", "-o", str(executable)]
                run(build, env=env)
                result = run([str(executable)], env=env)
                validate(result.stdout, compiler, opt, profiles, thresholds)
                print(f"PASS: {compiler} -{opt}: 18 exact cutoffs, six failure injections "
                      "per type, 2048 samples/type, four read-only threads/type, "
                      "rounding-mode rejection")

            for sanitizer, flag in (("address", "-fsanitize=address"),
                                    ("undefined", "-fsanitize=undefined")):
                executable = temporary / f"{compiler}_{sanitizer}"
                run([compiler, "-std=c23", "-O1", "-g", "-Wall", "-Wextra",
                     "-Werror", "-pedantic", "-pthread", flag,
                     "-fno-omit-frame-pointer", str(HERE / "threshold_lifecycle.c"),
                     "-lm", "-o", str(executable)], env=env)
                result = run([str(executable)], env=env)
                validate(result.stdout, compiler, "O2", profiles, thresholds)
                print(f"PASS: {compiler} {sanitizer}: 18 cutoffs; no sanitizer diagnostics")
    print("PASS: immutable reference SHA256 matches; all 4 normal and 4 sanitizer runs")
    print("NOTE: research only; not a production API, accepted ABI list, or libm error claim")


if __name__ == "__main__":
    main()
