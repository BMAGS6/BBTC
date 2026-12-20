#!/usr/bin/env python3
"""Verify real executable long-double ABI + libc compatibility, never by flag alone.

Reports explicit DEFAULT_OK / ALT_QUALIFIED / ALT_UNAVAILABLE / ALT_INCOMPATIBLE.
Qualifies only the six layer transitions, their neighbor cases and documented
libm/fenv witnesses. Does not certify pressure/density accuracy or all ABIs.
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
REF = HERE.parent / "EB5_2_A1_N3_PORTABILITY_REFERENCE_V1" / "portable_boundaries.c"
REF_SHA = "efb9d840501c88dbf912041f74d3ab5197985fecd08e63f1716740b00580fc78"
R = 6_356_766
HEIGHTS = (11_000, 20_000, 32_000, 47_000, 51_000, 71_000)
FAMILIES = ("float", "double", "long_double")
HEX = re.compile(r"^([+-]?)0x([0-9a-f]+)(?:\.([0-9a-f]*))?p([+-]?\d+)$", re.I)

if not __debug__:
    raise RuntimeError("Run scientific verification without Python -O")


def rational_from_hex(s: str) -> Fraction:
    m = HEX.fullmatch(s)
    if not m:
        raise ValueError(f"Not a valid hexadecimal C floating value: {s!r}")
    sign, whole, frac, exponent = m.groups()
    frac = frac or ""
    f = Fraction(int(whole + frac, 16), 16 ** len(frac))
    shift = int(exponent)
    f = f * (2 ** shift) if shift >= 0 else f / (2 ** (-shift))
    return -f if sign == "-" else f


def rows(raw: str) -> list[list[str]]:
    return [line.split(",") for line in raw.splitlines()]


def validate_preflight(raw: str) -> tuple[int, int]:
    records = rows(raw)
    if len(records) != 10 or records[0][0] != "PROFILE":
        raise ValueError("ABI preflight record count/type mismatch")
    _, radix, flt, dbl, mant, size, emin, emax = records[0]
    radix, flt, dbl, mant, size, emin, emax = map(int, (radix, flt, dbl, mant, size, emin, emax))
    if radix != 2 or (flt, dbl) != (24, 53) or not (24 <= mant <= 192) or size < 8:
        raise ValueError("Unsupported or inconsistent binary type inventory")
    if emin >= 0 or emax <= 0:
        raise ValueError("Unexpected floating-point exponent ranges")
    vals = {}
    for entry in records[1:9]:
        if len(entry) != 3 or entry[0] != "HEX":
            raise ValueError("Malformed long-double hex record")
        vals[entry[1]] = rational_from_hex(entry[2])
    if records[9] != ["ROUNDING", "nearest"] or len(vals) != 8:
        raise ValueError("Malformed preflight ending or duplicate hex key")
    eps = Fraction(1, 1 << (mant - 1))
    expected = {
        "one": Fraction(1), "half_three": Fraction(3, 2),
        "epsilon": eps, "above": 1 + eps,
        "fraction": Fraction(3, 4), "parsed": Fraction(3, 2),
        "fused": -(eps * eps),
    }
    for name, number in expected.items():
        if vals[name] != number:
            raise ValueError(f"C library / printf ABI disagreement at {name}: {vals[name]} != {number}")
    if not (vals["below"] < 1):
        raise ValueError("nextafterl downward step invalid")
    return mant, size


def validate_reference(raw: str, p: int, size: int) -> None:
    records = rows(raw)
    profiles = [r for r in records if r[0] == "PROFILE"]
    thresholds = [r for r in records if r[0] == "THRESHOLD"]
    cases = [r for r in records if r[0] == "CASE"]
    fmas = [r for r in records if r[0] == "FMA"]
    if (len(profiles), len(thresholds), len(cases), len(fmas)) != (3, 18, 90, 3):
        raise ValueError("Reference record count mismatch")
    if len(records) != 114:
        raise ValueError("Unexpected reference output records")
    profile_map = {}
    for row in profiles:
        if len(row) != 8 or row[1] not in FAMILIES:
            raise ValueError("Malformed reference profile")
        if row[1] in profile_map:
            raise ValueError("Duplicate family profile")
        profile_map[row[1]] = row
    long_profile = profile_map["long_double"]
    if (int(long_profile[3]), int(long_profile[4])) != (p, size):
        raise ValueError("Preflight and reference have differing long double formats")
    seen_t = set()
    cutoff_map = {}
    for row in thresholds:
        if len(row) != 5:
            raise ValueError("Malformed threshold record")
        _, family, hstr, ats, befores = row
        h = int(hstr)
        if family not in FAMILIES or h not in HEIGHTS or (family, h) in seen_t:
            raise ValueError("Duplicate/unknown threshold key")
        seen_t.add((family, h))
        at, before = rational_from_hex(ats), rational_from_hex(befores)
        cutoff = Fraction(R * h, R - h)
        if not before < cutoff <= at:
            raise ValueError(f"Threshold fails exact rational oracle: {family}, {h}")
        cutoff_map[family, h] = (before, at)
    if len(seen_t) != 18:
        raise ValueError("Missing threshold")
    seen_cases = set()
    for row in cases:
        if len(row) != 6:
            raise ValueError("Malformed neighbor case")
        _, family, hstr, offsetstr, zs, layerstr = row
        h, offset, layer = int(hstr), int(offsetstr), int(layerstr)
        key = (family, h, offset)
        if (family, h) not in cutoff_map or key in seen_cases or offset not in (-2, -1, 0, 1, 2):
            raise ValueError("Bad case key")
        seen_cases.add(key)
        z = rational_from_hex(zs)
        expected_layer = sum((R - boundary) * z >= R * boundary for boundary in HEIGHTS)
        if layer != expected_layer:
            raise ValueError(f"Wrong native layer for {key}: expected {expected_layer} got {layer}")
        before, at = cutoff_map[family, h]
        if offset == -1 and z != before or offset == 0 and z != at:
            raise ValueError("Neighbor case disagrees with cutoff")
    if len(seen_cases) != 90:
        raise ValueError("Missing neighbor case")
    seen_fma = set()
    for row in fmas:
        if len(row) != 3 or row[1] not in FAMILIES or row[1] in seen_fma:
            raise ValueError("Bad FMA record")
        seen_fma.add(row[1])
        fam = row[1]
        bits = int(profile_map[fam][3])
        expected = -Fraction(1, 1 << (2 * (bits - 1)))
        if rational_from_hex(row[2]) != expected:
            raise ValueError(f"Native FMA witness mismatch: {fam}")


def execute(command: list[str], env: dict[str, str], timeout: int = 25) -> subprocess.CompletedProcess[str]:
    return subprocess.run(command, text=True, stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, env=env, timeout=timeout)


def main() -> None:
    if hashlib.sha256(REF.read_bytes()).hexdigest() != REF_SHA:
        raise RuntimeError("Committed reference source SHA256 mismatch")
    env = {**os.environ, "LC_ALL": "C", "PYTHONDONTWRITEBYTECODE": "1"}
    accepted = 0
    incompatible = 0
    unavailable = 0
    with tempfile.TemporaryDirectory(prefix="bbtc_a1_n3_abi_probe_") as tmp:
        for compiler in ("gcc", "clang"):
            rejected = execute([compiler, "-std=c23", "-O2", "-ffast-math", "-c",
                                str(HERE / "abi_probe.c"), "-o",
                                str(Path(tmp) / f"{compiler}_fastmath.o")], env)
            if rejected.returncode == 0 or "prohibits -ffast-math" not in rejected.stderr:
                raise RuntimeError(f"{compiler}: -ffast-math rejection was not enforced")
            for label, flags in (("default", []), ("ld64", ["-mlong-double-64"]),
                                 ("ld128", ["-mlong-double-128"])):
                identifier = f"{compiler} {label}"
                prefix = Path(tmp) / f"{compiler}_{label}"
                base = [compiler, "-std=c23", "-O2", "-Wall", "-Wextra",
                        "-Werror", "-pedantic", *flags]
                prog = prefix.with_suffix(".probe")
                cmd = [*base, str(HERE / "abi_probe.c"), "-lm", "-o", str(prog)]
                build = execute(cmd, env)
                if build.returncode != 0:
                    if label == "default":
                        raise RuntimeError(f"{identifier}: default profile compile failure\n{build.stderr}")
                    unavailable += 1
                    print(f"ALT_UNAVAILABLE {identifier}: compiler/linker rejected flag/profile")
                    continue
                attempt = execute([str(prog)], env)
                if attempt.returncode != 0:
                    if label == "default":
                        raise RuntimeError(f"{identifier}: default ABI preflight failure\n{attempt.stderr}")
                    incompatible += 1
                    print(f"ALT_INCOMPATIBLE {identifier}: preflight failed "
                          f"(exit={attempt.returncode}, diagnostic={attempt.stderr.strip()[:120]!r})")
                    continue
                try:
                    bits, size = validate_preflight(attempt.stdout)
                except ValueError as exc:
                    if label == "default":
                        raise RuntimeError(f"{identifier}: default ABI preflight invalid: {exc}") from exc
                    incompatible += 1
                    print(f"ALT_INCOMPATIBLE {identifier}: {exc}")
                    continue
                reference_program = prefix.with_suffix(".reference")
                reference_build = execute([*base, str(REF), "-lm", "-o", str(reference_program)], env)
                if reference_build.returncode != 0:
                    if label == "default":
                        raise RuntimeError(f"{identifier}: default reference compile failure\n{reference_build.stderr}")
                    incompatible += 1
                    print(f"ALT_INCOMPATIBLE {identifier}: reference link/build failure")
                    continue
                reference_result = execute([str(reference_program)], env)
                if reference_result.returncode != 0:
                    if label == "default":
                        raise RuntimeError(f"{identifier}: default exact-reference execution failure\n{reference_result.stderr}")
                    incompatible += 1
                    print(f"ALT_INCOMPATIBLE {identifier}: reference execution failure")
                    continue
                try:
                    validate_reference(reference_result.stdout, bits, size)
                except ValueError as exc:
                    if label == "default":
                        raise RuntimeError(f"{identifier}: default exact-reference failed: {exc}") from exc
                    incompatible += 1
                    print(f"ALT_INCOMPATIBLE {identifier}: {exc}")
                    continue
                accepted += 1
                status = "DEFAULT_OK" if label == "default" else "ALT_QUALIFIED"
                print(f"{status} {identifier}: radix=2, long_double p={bits}, bytes={size}; "
                      "18 exact thresholds, 90 neighbors, 3 FMA witnesses")
    if accepted < 2:
        raise RuntimeError("Default compiler profiles were not both qualified")
    print(f"SUMMARY: qualified={accepted}, incompatible={incompatible}, unavailable={unavailable}")
    print("NOTE: alternate -mlong-double flags do NOT constitute independent OS/libc builds;")
    print("      valid alternate results qualify this narrow profile only, not an ABI support policy.")


if __name__ == "__main__":
    main()
