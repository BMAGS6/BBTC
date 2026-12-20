#!/usr/bin/env python3
"""Compile, independently check, and benchmark A1-N3 exact vs fast classification.

This script writes executables ONLY in TemporaryDirectory, reads committed
reference files, and never modifies the BBTC repository. Timings are observations
on this host, not static expected artifacts or universal performance promises.
"""
from __future__ import annotations

import csv
import hashlib
import os
from fractions import Fraction
from pathlib import Path
import re
import subprocess
import tempfile

if not __debug__:
    raise RuntimeError("Run this scientific test without Python -O / PYTHONOPTIMIZE")

HERE = Path(__file__).resolve().parent
REFERENCE = HERE.parent / "EB5_2_A1_N3_PORTABILITY_REFERENCE_V1"
REFERENCE_C = REFERENCE / "portable_boundaries.c"
REFERENCE_SHA256 = "efb9d840501c88dbf912041f74d3ab5197985fecd08e63f1716740b00580fc78"
R = 6_356_766
HEIGHTS = (11_000, 20_000, 32_000, 47_000, 51_000, 71_000)
FAMILIES = ("float", "double", "long_double")
HEX_PATTERN = re.compile(r"^([+-]?)0x([0-9a-f]+)(?:\.([0-9a-f]*))?p([+-]?\d+)$", re.I)


def as_exact_fraction(s: str) -> Fraction:
    """Parse C %a/%La in exact rational arithmetic, never through Python float."""
    match = HEX_PATTERN.fullmatch(s)
    if match is None:
        raise ValueError(f"Invalid native hexadecimal representation {s!r}")
    sign, whole, fractional, exp = match.groups()
    fractional = fractional or ""
    m = int(whole + fractional, 16)
    value = Fraction(m, 16 ** len(fractional))
    exponent = int(exp)
    if exponent >= 0:
        value *= 2 ** exponent
    else:
        value /= 2 ** (-exponent)
    return -value if sign == "-" else value


def baseline_rows() -> tuple[dict[tuple[str, str, str], dict], dict[tuple[str, str, str, int], dict]]:
    with (REFERENCE / "abi_profiles.csv").open(newline="", encoding="utf-8") as f:
        profiles = {(r["compiler"], r["optimization"], r["family"]): r
                    for r in csv.DictReader(f)}
    with (REFERENCE / "thresholds.csv").open(newline="", encoding="utf-8") as f:
        thresholds = {(r["compiler"], r["optimization"], r["family"],
                       int(r["geopotential_boundary_m"])): r
                      for r in csv.DictReader(f)}
    return profiles, thresholds


def compile_program(compiler: str, opt: str, dest: Path) -> None:
    cmd = [compiler, "-std=c23", f"-{opt}", "-Wall", "-Wextra", "-Werror",
           "-pedantic", str(HERE / "fastpath_benchmark.c"), "-lm", "-o", str(dest)]
    subprocess.run(cmd, check=True, text=True, stdout=subprocess.PIPE,
                   stderr=subprocess.PIPE, env={**os.environ, "LC_ALL": "C"})


def verify_report(output: str, compiler: str, opt: str,
                  old_profiles: dict, old_thresholds: dict) -> list[tuple]:
    records = [line.split(",") for line in output.strip().splitlines()]
    counts = {kind: sum(r[0] == kind for r in records) for kind in
              ("BENCHMARK", "SETTINGS", "THRESHOLD", "VERIFIED", "TIME", "SINK")}
    assert counts == {"BENCHMARK": 1, "SETTINGS": 1, "THRESHOLD": 18,
                      "VERIFIED": 3, "TIME": 3, "SINK": 1}, counts
    assert len(records) == sum(counts.values()), "Unexpected C output lines"
    assert records[0] == ["BENCHMARK", "scientific-reference-only",
                          "do-not-use-as-production-claim"]
    assert records[1] == ["SETTINGS", "2048", "5", "96", "3"]

    threshold_keys = set()
    for row in records:
        if row[0] != "THRESHOLD":
            continue
        assert len(row) == 5, row
        _, family, h_s, threshold_s, before_s = row
        h = int(h_s)
        assert family in FAMILIES and h in HEIGHTS
        key = (family, h)
        assert key not in threshold_keys
        threshold_keys.add(key)
        cut = Fraction(R * h, R - h)
        at = as_exact_fraction(threshold_s)
        before = as_exact_fraction(before_s)
        assert before < cut <= at, (compiler, opt, family, h, before, cut, at)
        assert at > before, "Threshold must follow its predecessor"

        old = old_thresholds.get((compiler, opt, family, h))
        if old is not None:
            profile = old_profiles[(compiler, opt, family)]
            # Verify old threshold only for same format; different ABI snapshots
            # are not expected to match.
            current = [r for r in records if r[0] == "TIME" and r[1] == family]
            assert len(current) == 1
            _, _, p_s, size_s, *_ = current[0]
            if (profile["radix"] == "2" and
                profile["mantissa_bits"] == p_s and
                profile["storage_bytes"] == size_s):
                assert at == as_exact_fraction(old["threshold_hex"])
                assert before == as_exact_fraction(old["predecessor_hex"])
    assert len(threshold_keys) == 18

    verified = [r for r in records if r[0] == "VERIFIED"]
    assert {r[1] for r in verified} == set(FAMILIES)
    assert all(r[2:] == ["2048", "6"] for r in verified)

    timings = []
    for r in records:
        if r[0] != "TIME":
            continue
        assert len(r) == 8
        _, family, p, storage, init, fast, exact, ratio = r
        assert family in FAMILIES
        assert 1 <= int(p) <= 192 and int(storage) >= 4
        assert int(init) >= 0
        assert float(fast) > 0 and float(exact) > 0 and float(ratio) > 0
        assert abs(float(exact) / float(fast) - float(ratio)) < 0.2
        timings.append((compiler, opt, family, p, storage, init, fast, exact, ratio))
    assert len(timings) == 3
    return timings


def verify_fast_math_rejected(compiler: str, destination: Path) -> None:
    cmd = [compiler, "-std=c23", "-O2", "-ffast-math", "-c",
           str(HERE / "fastpath_benchmark.c"), "-o", str(destination)]
    r = subprocess.run(cmd, text=True, stdout=subprocess.PIPE,
                       stderr=subprocess.PIPE, env={**os.environ, "LC_ALL": "C"})
    if r.returncode == 0 or "A1-N3 scientific experiment forbids -ffast-math" not in r.stderr:
        raise RuntimeError(f"{compiler}: fast-math exclusion was not enforced")


def main() -> None:
    actual = hashlib.sha256(REFERENCE_C.read_bytes()).hexdigest()
    if actual != REFERENCE_SHA256:
        raise RuntimeError(f"Published exact-reference C SHA256 mismatch: {actual}")

    old_profiles, old_thresholds = baseline_rows()
    all_timings = []
    with tempfile.TemporaryDirectory(prefix="bbtc_a1_n3_fastbench_") as directory:
        temp = Path(directory)
        for compiler in ("gcc", "clang"):
            verify_fast_math_rejected(compiler, temp / f"{compiler}_fastmath.o")
            for opt in ("O0", "O2"):
                executable = temp / f"{compiler}_{opt}"
                compile_program(compiler, opt, executable)
                result = subprocess.run([str(executable)], check=True, text=True,
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                        env={**os.environ, "LC_ALL": "C"})
                rows = verify_report(result.stdout, compiler, opt,
                                     old_profiles, old_thresholds)
                all_timings.extend(rows)
                print(f"PASS: {compiler} -{opt}: 18 rational cutoffs, "
                      "3 native families x 2048 comparison cases; "
                      "fast-math excluded")

    print("PASS: all 72 cutoff witnesses checked using independent Python fractions")
    print("PASS: original exact-reference source matches published SHA-256")
    print("\nMeasured medians (ns per classification, host-specific; ratio = exact / fast):")
    print("compiler opt type         bits bytes init_ns  fast_ns  exact_ns  ratio")
    for c, opt, fam, bits, size, init, fast, exact, ratio in all_timings:
        print(f"{c:<8} {opt:<3} {fam:<12} {bits:>4} {size:>5} "
              f"{init:>7} {float(fast):>8.2f} {float(exact):>9.2f} {float(ratio):>6.1f}x")
    print("NOTE: no production selection, ABI-wide guarantee, or numerical tolerance approved.")


if __name__ == "__main__":
    main()
