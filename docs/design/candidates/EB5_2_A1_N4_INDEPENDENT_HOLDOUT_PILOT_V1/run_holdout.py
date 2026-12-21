#!/usr/bin/env python3
"""Research-only BBTC A1-N4 independent four-output holdout runner.

This is NOT a re-run of the earlier V3 benchmark: the input generator is new,
the analytic oracle is implemented independently in independent_model.py,
and previously committed V3 stress inputs are excluded from the RANDOM holdout
partition. The specifically targeted boundary and knot cases may overlap
historic research, and are transparently labeled as regression probes.

For each represented-native input the program compares all four V3 outputs to
110-digit Decimal USSA76 A1 values. It reports both absolute/relative errors
and output-ULP error; it does NOT accept any production numerical tolerance.
No production source, reference CSV, Git state, or existing source is modified.
All C binaries live inside a TemporaryDirectory and all outputs go to stdout.
"""
from __future__ import annotations

import csv
from decimal import Decimal, localcontext
from fractions import Fraction
import hashlib
import os
from pathlib import Path
import subprocess
import tempfile

from independent_model import RADIUS_M, from_hex, reference

HERE = Path(__file__).resolve().parent
CANDIDATES = HERE.parent
V3 = CANDIDATES / "EB5_2_A1_3_CORRECTED_EVALUATOR_V3"
STRESS = CANDIDATES / "EB5_2_A1_3_STRESS_V1" / "stress_reference.csv"
SEED = b"BBTC-A1-N4-INDEPENDENT-HOLDOUT-PILOT-V1-2026-12-20"
FAMILIES = {"float": (24, 4), "double": (53, 8), "long_double": (64, 16)}
COMPILERS = ("gcc", "clang")
OPTIMIZATIONS = ("O0", "O2")
QUANTITIES = ("kinetic_temperature_K", "absolute_pressure_Pa", "density_kg_m3",
              "formal_speed_of_sound_m_s")
PROVISIONAL_SCREEN = {
    "float": (4, 16, 16, 4),
    "double": (4, 16, 8, 4),
    "long_double": (4, 16, 16, 4),
}

if not __debug__:
    raise RuntimeError("Scientific tests cannot use Python -O / PYTHONOPTIMIZE")


def twice_power(exponent: int) -> Fraction:
    """Exact positive power of two for any integral exponent."""
    return Fraction(1 << exponent) if exponent >= 0 else Fraction(1, 1 << -exponent)


def binary_exponent(x: Fraction) -> int:
    """Find e such that 2**e <= x < 2**(e+1), using integers only."""
    assert x > 0
    n, d = x.numerator, x.denominator
    e = n.bit_length() - d.bit_length()
    if x < twice_power(e):
        e -= 1
    return e


def round_to_native(x: Fraction, p: int) -> Fraction:
    """Round a nonnegative rational to a p-bit radix-2 value, ties-to-even.

    For the A1 testing domain we deliberately avoid exponent underflow; all
    nonzero samples are ordinary normalized numbers. This reproduces native
    input quantization but does not presume any C bitfield layout or cast a
    `long double` through Python's binary64 `float`.
    """
    if x < 0:
        raise ValueError("Only nonnegative candidate altitudes are generated")
    if x == 0:
        return Fraction(0)
    e = binary_exponent(x)
    ulp = twice_power(e - (p - 1))
    scaled = x / ulp
    whole, remainder = divmod(scaled.numerator, scaled.denominator)
    twice_remainder = 2 * remainder
    if twice_remainder > scaled.denominator or (
        twice_remainder == scaled.denominator and (whole & 1)
    ):
        whole += 1
    return whole * ulp


def neighbor(x: Fraction, p: int, offset: int) -> Fraction:
    """Step across actual adjacent p-bit values, including binade boundaries.

    At x=2**e the predecessor spacing is HALF the forward spacing. Handling
    this explicitly is essential to the first-on-or-above cutoff proof.
    """
    assert round_to_native(x, p) == x and x > 0
    z = x
    for _ in range(abs(offset)):
        e = binary_exponent(z)
        step = twice_power(e - (p - 1))
        if offset > 0:
            z += step
        else:
            if z == twice_power(e):
                step /= 2
            z -= step
        assert round_to_native(z, p) == z
    return z


def exact_native_hex(x: Fraction) -> str:
    """Serialize any supported binary rational using C's hexadecimal syntax.

    This intentionally emits integer-significand notation (e.g. 0x1234p-8),
    which is valid for strtof/strtod/strtold and avoids decimal conversion.
    """
    if x == 0:
        return "0x0p+0"
    if x < 0:
        return "-" + exact_native_hex(-x)
    numerator = x.numerator
    denominator = x.denominator
    if denominator & (denominator - 1):
        raise ValueError("Not an exact binary rational")
    exponent = -(denominator.bit_length() - 1)
    while numerator % 2 == 0:
        numerator //= 2
        exponent += 1
    return f"0x{numerator:x}p{exponent:+d}"


def prior_native_inputs() -> set[tuple[str, Fraction]]:
    """Fingerprint historic stress cases, without reading their old answers.

    The old CSV serves ONLY as a collision-exclusion catalog. It is NEVER
    consulted for pressure, temperature, density or sound-speed references.
    """
    if not STRESS.is_file():
        raise FileNotFoundError(f"Required historical holdout-exclusion CSV: {STRESS}")
    previous: set[tuple[str, Fraction]] = set()
    with STRESS.open(encoding="utf-8", newline="") as fp:
        for row in csv.DictReader(fp):
            previous.add((row["family"], from_hex(row["exact_hex_altitude_m"])))
    if len(previous) < 100:
        raise RuntimeError("Historical exclusion inventory unexpectedly small")
    return previous


def cutoff_above(h: int, p: int) -> Fraction:
    """Find the first p-bit altitude at/above the exact geometric cutoff."""
    cutoff = Fraction(RADIUS_M * h, RADIUS_M - h)
    z = round_to_native(cutoff, p)
    if z < cutoff:
        z = neighbor(z, p, 1)
    before = neighbor(z, p, -1)
    assert before < cutoff <= z
    return z


def fresh_case(family: str, p: int, band: int, sample: int,
               lo: Fraction, hi: Fraction, previous: set, included: set) -> Fraction:
    """Generate a stable, independent SHA-256-stratified interior holdout.

    The domain is split at actual geometric layer cutoffs plus 80/86 km.
    SHA-256-derived fractions avoid inheriting the prior tests' PRNG/grid.
    Previously sampled points are rejected and deterministically rehashed.
    """
    for attempt in range(256):
        payload = (SEED + f"|{family}|{band}|{sample}|{attempt}".encode("ascii"))
        digest = hashlib.sha256(payload).digest()
        u = Fraction(int.from_bytes(digest[:16], "big") + 1, (1 << 128) + 2)
        z = round_to_native(lo + (hi - lo) * u, p)
        key = (family, z)
        if lo < z < hi and key not in previous and key not in included:
            return z
    raise RuntimeError("Unable to construct a fresh non-overlapping holdout")


def make_cases(previous: set) -> list[tuple[str, str, str, Fraction]]:
    """Build targeted regression cases plus a disjoint, newly seeded holdout.

    The labeled target cases intentionally contain some historic boundary/knot
    probes. They are NOT misrepresented as independent holdout observations.
    """
    cuts = [Fraction(RADIUS_M * h, RADIUS_M - h)
            for h in (11_000, 20_000, 32_000, 47_000, 51_000, 71_000)]
    bands = [Fraction(0), *cuts, Fraction(80_000), Fraction(86_000)]
    cases = []
    for family, (p, _size) in FAMILIES.items():
        included: set[tuple[str, Fraction]] = set()

        def add(tag: str, z: Fraction):
            if 0 <= z <= 86_000 and (family, z) not in included:
                included.add((family, z))
                cases.append((family, tag, exact_native_hex(z), z))

        for z in (Fraction(0), Fraction(1), Fraction(10_000),
                  Fraction(80_000), Fraction(86_000)):
            add("target_domain", round_to_native(z, p))
        for h in (11_000, 20_000, 32_000, 47_000, 51_000, 71_000):
            mid = cutoff_above(h, p)
            for delta in (-2, -1, 0, 1, 2):
                add("target_layer_boundary", neighbor(mid, p, delta))
        for i in range(13):
            knot = Fraction(80_000 + 500 * i)
            for delta in (-2, -1, 0, 1, 2):
                if delta == 0:
                    add("target_mass_knot", knot)
                else:
                    add("target_mass_knot", neighbor(knot, p, delta))

        for band in range(len(bands) - 1):
            lo, hi = bands[band:band + 2]
            for sample in range(60):
                z = fresh_case(family, p, band, sample, lo, hi,
                               previous, included)
                add("new_random_holdout", z)
        assert sum(row[0] == family and row[1] == "new_random_holdout"
                   for row in cases) == 8 * 60
    return cases


def verify_old_sources() -> None:
    """Reject mutated V3 evaluator sources before compiling a test binary."""
    if not (V3 / "SHA256SUMS").is_file():
        raise RuntimeError("Missing original V3 immutable manifest")
    run(["sha256sum", "--check", "SHA256SUMS"], cwd=V3)


def run(argv: list[str], *, cwd: Path | None = None,
        text_input: str | None = None) -> str:
    """One fatal-on-error process wrapper; no system shell or repo writes."""
    env = {**os.environ, "LC_ALL": "C", "PYTHONDONTWRITEBYTECODE": "1"}
    process = subprocess.run(argv, cwd=cwd, env=env, input=text_input,
                             capture_output=True, text=True, check=False,
                             timeout=180)
    if process.returncode != 0:
        raise RuntimeError(f"Command failed ({process.returncode}): {argv!r}\n"
                           f"stdout: {process.stdout[-1400:]}\n"
                           f"stderr: {process.stderr[-2800:]}")
    return process.stdout


def profile(program: str) -> None:
    """Require the ABI used for the V3 experimental hexadecimal thresholds."""
    lines = run([program, "--profile"]).splitlines()
    observed = {}
    for line in lines:
        family, radix, bits, size = line.split(",")
        observed[family] = (int(radix), int(bits), int(size))
    expected = {f: (2, *description) for f, description in FAMILIES.items()}
    if observed != expected:
        raise RuntimeError(f"V3 research source unsupported ABI {observed!r}, want {expected!r}")


def decimal_value(x: Fraction) -> Decimal:
    """Convert an exact binary rational in the 110-digit measurement context."""
    return Decimal(x.numerator) / Decimal(x.denominator)


def run_one(compiler: str, optimization: str, cases: list, expected: dict,
            directory: Path) -> None:
    """Compile unchanged V3 C23, run its self-tests, and score all 4 outputs."""
    binary = directory / f"a1_v3_{compiler}_{optimization}"
    command = [compiler, "-std=c23", f"-{optimization}", "-Wall", "-Wextra",
               "-Wpedantic", "-Werror", "-fno-fast-math", "-ffp-contract=off",
               "-I", str(V3), str(V3 / "evaluator_driver.c"),
               *(str(V3 / "threshold_fma" / f"evaluator_{f}.c") for f in FAMILIES),
               "-lm", "-o", str(binary)]
    run(command)
    run([str(binary), "--selftest"])
    profile(str(binary))

    payload = "".join(f"{fam}\t{hexx}\n" for fam, _tag, hexx, _x in cases)
    records = run([str(binary)], text_input=payload).splitlines()
    if len(records) != len(cases):
        raise RuntimeError(f"V3 output length differs: {len(records)} != {len(cases)}")

    # One record per (native family, output), no commingling of different
    # `long double` ULP widths. `screen_fail` is a warning counter only.
    stats: dict[tuple[str, int], dict] = {}
    with localcontext() as ctx:
        ctx.prec = 110
        for case, record in zip(cases, records, strict=True):
            fam, tag, hexx, _z = case
            parts = record.split("\t")
            if len(parts) != 5 or parts[0] != "0":
                raise RuntimeError(f"V3 failure or malformed output {fam} {hexx}: {record}")
            p, _size = FAMILIES[fam]
            _, ideal = expected[(fam, hexx)]
            for index, literal in enumerate(parts[1:]):
                value = from_hex(literal)
                if value <= 0:
                    raise RuntimeError(f"Nonpositive atmospheric output: {fam} {literal}")
                observed = decimal_value(value)
                target = ideal[index]
                absolute = abs(observed - target)
                relative = absolute / target
                scale = twice_power(binary_exponent(value) - (p - 1))
                ulp = absolute / decimal_value(scale)
                key = (fam, index)
                s = stats.setdefault(key, dict(max_ulp=Decimal(0), max_rel=Decimal(0),
                                               max_abs=Decimal(0), worst="", screen=0))
                if ulp > s["max_ulp"]:
                    s["max_ulp"] = ulp
                    s["worst"] = f"{tag}:{hexx}"
                s["max_rel"] = max(s["max_rel"], relative)
                s["max_abs"] = max(s["max_abs"], absolute)
                if ulp > PROVISIONAL_SCREEN[fam][index]:
                    s["screen"] += 1

    print(f"PASS: {compiler} -{optimization}: {len(cases)} native requests; "
          "V3 selftest + ABI profile + four-output comparisons")
    for (fam, index), data in sorted(stats.items()):
        print(f"  {fam:<12} {QUANTITIES[index]:<26} "
              f"ULP_max={data['max_ulp']:.4f} "
              f"relative_max={data['max_rel']:.3E} "
              f"abs_max={data['max_abs']:.3E} "
              f"screen_exceed={data['screen']} "
              f"worst={data['worst']}")


def main() -> None:
    verify_old_sources()
    history = prior_native_inputs()
    cases = make_cases(history)
    randomized = [row for row in cases if row[1] == "new_random_holdout"]
    assert len(randomized) == 3 * 480
    assert all((fam, z) not in history for fam, _, _, z in randomized)
    assert len(set((fam, z) for fam, _, _, z in cases)) == len(cases)

    digest = hashlib.sha256("".join(f"{a}|{b}|{c}\n" for a, b, c, _ in cases)
                            .encode("ascii")).hexdigest()
    print("===== HOLDOUT INVENTORY =====")
    print(f"case_count={len(cases)}; fresh_random={len(randomized)}; "
          f"targeted_regression={len(cases) - len(randomized)}")
    print(f"new_input_catalog_sha256={digest}")
    print("Fresh random inputs are absent from the committed V3 stress catalog; "
          "targeted boundary cases may overlap by design.")

    with localcontext() as ctx:
        ctx.prec = 110
        expected = {(family, hexx): reference(z) for family, _tag, hexx, z in cases}
    print("PASS: independent 110-digit Decimal reference constructed from D01-D09 "
          "and exact Fraction inputs")
    with tempfile.TemporaryDirectory(prefix="bbtc_a1_n4_holdout_") as tmp:
        for cc in COMPILERS:
            for opt in OPTIMIZATIONS:
                run_one(cc, opt, cases, expected, Path(tmp))

    print("===== HOLDOUT PILOT COMPLETE =====")
    print("RESEARCH ONLY: screening thresholds are NOT accepted tolerances; "
          "finite holdouts do NOT prove global bounds.")
    print("No original V3 source, historical CSV, or production BBTC code changed.")


if __name__ == "__main__":
    main()
