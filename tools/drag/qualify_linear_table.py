#!/usr/bin/env python3
"""Drag-1b2: independent exact-rational oracle for BBTC's native linear table.

The C measurement driver calls the *real linked BBTC implementation*, not a
Python transliteration. Its `%a` / `%La` records give the fully rounded native
inputs and outputs. This program reconstructs those binary values exactly as
`fractions.Fraction` and evaluates a mathematical line without reproducing
BBTC's floating-point interpolation steps.

This is an engineering CHARACTERIZATION test, not proof of correct rounding,
physics accuracy, verified drag coefficients, or support for arbitrary fenv.
Python's `float` is never used to convert native long-double data. The random
corpus and sample identifiers are reproducible for a fixed seed and format.

Example::
    python3 tools/drag/qualify_linear_table.py \\
        --driver /path/to/bbtc_linear_table_oracle_driver \\
        --cases 512 --seed 0xB16B2 \\
        --report /tmp/bbtc-linear-oracle.json

Exit codes: 0 all protocol/status and preliminary scale-error checks pass;
1 qualification test failure; 2 invalid command/tool/environment.
"""

from __future__ import annotations

import argparse
from decimal import Decimal, localcontext
from fractions import Fraction
import json
from pathlib import Path
import random
import re
import subprocess
import sys
from typing import NamedTuple, Optional

HEX_PATTERN = re.compile(r"^([+-]?)0x([0-9a-f]+)(?:\.([0-9a-f]*))?p([+-]?\d+)$", re.I)
FAMILIES = ("f", "d", "l")
SEED = 0xB16B2


class OracleError(ValueError):
    """Malformed native test evidence or an unsupported floating-point ABI."""


class Format(NamedTuple):
    """Binary format metadata reported by the compiled C test driver."""

    radix: int
    precision: int
    min_exp: int
    max_exp: int


def power_two(exponent: int) -> Fraction:
    """Return exactly 2**exponent without any floating-point operations."""
    return Fraction(1 << exponent) if exponent >= 0 else Fraction(1, 1 << -exponent)


def hexadecimal_to_fraction(value: str) -> Fraction:
    """Decode a C99 `%a` or `%La` hexadecimal value into an exact Fraction.

    A hexadecimal mantissa's fractional nibbles have denominator 16**N.
    Thus `0xf.fp+1` becomes (255/16)*2 == 255/8, including on x87 extended
    precision systems whose `%La` format uses 0xf rather than 0x1.
    Negative zero compares numerically equal to zero; signed-zero semantics
    belong to Drag-1b1's separate functional tests.
    """
    match = HEX_PATTERN.fullmatch(value)
    if match is None:
        raise OracleError(f"not a finite C hexadecimal float: {value!r}")
    sign, whole, fraction, exponent_text = match.groups()
    fractional = fraction or ""
    mantissa = int(whole + fractional, 16)
    exponent = int(exponent_text) - 4 * len(fractional)
    result = Fraction(mantissa) * power_two(exponent)
    return -result if sign == "-" else result


def interpolation_exact(x0: Fraction, y0: Fraction,
                        x1: Fraction, y1: Fraction, x: Fraction) -> Fraction:
    """Mathematical interpolation in exact integers and rational numbers.

    This is independent of BBTC's FMA, divided spans, scaling decisions, or
    intermediate rounding. It is intentionally based on the *actual* finite
    binary input records, not the text requested by the Python generator.
    """
    if not x0 < x1 or not x0 <= x <= x1:
        raise OracleError("driver returned an invalid test interval or query")
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


def floor_log2_positive(value: Fraction) -> int:
    """Compute floor(log2(value)) exactly, even near powers of two."""
    if value <= 0:
        raise OracleError("log2 oracle requires a positive rational")
    exponent = value.numerator.bit_length() - value.denominator.bit_length()
    if value < power_two(exponent):
        exponent -= 1
    return exponent


def ulp_at(reference: Fraction, fmt: Format) -> Fraction:
    """Spacing of a binary type at the exact reference's exponent scale.

    At normal magnitudes the ULP is 2**(floor(log2(abs(y))) - p + 1).
    In the subnormal/zero range it is the constant 2**(emin-p), where
    C's `MIN_EXP` is one greater than the unbiased exponent of MIN normal.
    The ULP is a *reference-scale measurement*, not an adjacent-float distance
    at the computed output or a promise of correctly rounded arithmetic.
    """
    exponent = fmt.min_exp - fmt.precision
    if reference:
        exponent = max(exponent,
                       floor_log2_positive(abs(reference)) - fmt.precision + 1)
    return power_two(exponent)


def ordinate_cancellation_indicator(
    x0: Fraction, y0: Fraction, x1: Fraction, y1: Fraction,
    x: Fraction, exact: Fraction,
) -> Optional[Fraction]:
    """Measure cancellation between exact weighted ordinate contributions.

    Let w=(x-x0)/(x1-x0) and A=(1-w)*y0, B=w*y1. For a nonzero exact
    answer A+B, report (abs(A)+abs(B))/abs(A+B). This is at least one when
    the contributions have the same sign and grows when opposing terms nearly
    cancel. It is an *ordinate-contribution cancellation indicator*, NOT the
    full condition number of the five-input interpolation problem: it does
    not quantify coordinate quantization or perturbations to x, x0, and x1.

    The exact-zero case has no finite relative denominator and returns None;
    callers must inspect its absolute error separately. Computation uses only
    Fraction and is independent of BBTC's floating-point implementation.
    """
    if x1 <= x0 or x < x0 or x > x1:
        raise OracleError("cancellation indicator requires a valid interval")
    if exact == 0:
        return None
    weight = (x - x0) / (x1 - x0)
    left = (1 - weight) * y0
    right = weight * y1
    return (abs(left) + abs(right)) / abs(exact)


def scientific(value: Fraction) -> str:
    """Compact JSON-safe scientific notation without converting via double."""
    with localcontext() as ctx:
        ctx.prec = 14
        ctx.Emax = 999999
        ctx.Emin = -999999
        return format(Decimal(value.numerator) / Decimal(value.denominator), ".8E")


def hexadecimal_integer_times_power(integer: int, exponent: int) -> str:
    """Produce a hexadecimal literal with an exact integer significand."""
    if integer == 0:
        return "0x0p+0"
    sign = "-" if integer < 0 else ""
    return f"{sign}0x{abs(integer):x}p{exponent:+d}"


def corpus(fmt: Format, family: str, count: int, seed: int) -> list[tuple[str, ...]]:
    """Create synthetic, reproducible, two-node requests in native range.

    Random endpoints are small integers multiplied by powers of two, so all
    input values are exactly representable in formats with >=24 significant
    bits. Axes receive independent exponents to expose scale sensitivity.
    Selected exponents cover subnormal, central, and near-upper-normal scales.
    Families deliberately use separate stable random streams to make results
    reproducible without depending on test-order scheduling.
    """
    if fmt.radix != 2 or fmt.precision < 24:
        raise OracleError(f"unsupported binary format for {family}: {fmt!r}")
    default = "0x0p+0"
    one = "0x1p+0"
    two = "0x1p+1"
    half = "0x1p-1"
    base = [
        (default, default, two, two, one),
        (default, one, two, default, half),
        ("-MAX", "-MAX", "MAX", "MAX", default),
        ("-MAX", "MAX", "MAX", "-MAX", default),
        (default, "-MAX", two, "MAX", one),
        (default, "MAX", two, "-MAX", one),
        ("0x0p+0", "0x1p+0", "0x1p+0", "0x0p+0", "0x1p-2"),
        ("-0x1p+0", "0x1p+0", "0x1p+0", "-0x1p+0", default),
        ("0x0p+0", "0x0p+0", "0x1p+0", "0x1p+0", "0x1p-2"),
    ]
    rng = random.Random(seed ^ {"f": 0xF1, "d": 0xD2, "l": 0x13}[family])
    min_sub_power = fmt.min_exp - fmt.precision
    exponents = [0, -1, 1, -32, 32, -64, 64,
                 min_sub_power, fmt.min_exp + 1, fmt.max_exp - 20]
    exponents = [e for e in exponents
                 if fmt.min_exp - fmt.precision <= e <= fmt.max_exp - 20]
    for _ in range(count):
        x_power = rng.choice(exponents)
        y_power = rng.choice(exponents)
        xbase = rng.randint(-10000, 10000)
        gap = rng.randint(2, 160)
        offset = rng.randint(1, gap - 1)
        y0 = rng.randint(-10000, 10000)
        y1 = rng.randint(-10000, 10000)
        base.append((
            hexadecimal_integer_times_power(xbase, x_power),
            hexadecimal_integer_times_power(y0, y_power),
            hexadecimal_integer_times_power(xbase + gap, x_power),
            hexadecimal_integer_times_power(y1, y_power),
            hexadecimal_integer_times_power(xbase + offset, x_power),
        ))
    return base


def format_metadata(output: str) -> dict[str, Format]:
    """Require exactly the three named compiler-native formats."""
    formats: dict[str, Format] = {}
    for row in output.splitlines():
        fields = row.split()
        if len(fields) != 6 or fields[0] != "M" or fields[1] not in FAMILIES:
            raise OracleError(f"malformed driver metadata: {row!r}")
        family = fields[1]
        if family in formats:
            raise OracleError(f"duplicate driver metadata for {family}")
        formats[family] = Format(*(int(v) for v in fields[2:]))
        if formats[family].radix != 2:
            raise OracleError("only exact binary ULP measurements are supported")
    if set(formats) != set(FAMILIES):
        raise OracleError("driver omitted at least one native scalar family")
    return formats


def run(driver: Path, count: int, seed: int) -> dict:
    """Execute the real C implementation, measure error, collect first faults."""
    if count < 1 or count > 100000:
        raise OracleError("--cases must be between 1 and 100000")
    metadata_result = subprocess.run([str(driver)], input="", text=True,
                                     capture_output=True, check=True)
    formats = format_metadata(metadata_result.stdout)
    requests: list[tuple[str, tuple[str, ...]]] = []
    for family in FAMILIES:
        requests.extend((family, record)
                        for record in corpus(formats[family], family, count, seed))
    input_text = "".join(" ".join((family, *values)) + "\n"
                         for family, values in requests)
    output = subprocess.run([str(driver)], input=input_text, text=True,
                            capture_output=True, check=True)
    lines = output.stdout.splitlines()
    if len(lines) != len(requests) + 3:
        raise OracleError("driver returned wrong number of reply rows")
    if format_metadata("\n".join(lines[:3])) != formats:
        raise OracleError("driver metadata changed during measurement")

    totals: dict[str, dict] = {}
    for family in FAMILIES:
        totals[family] = {
            "samples": 0, "failure_count": 0,
            "max_ulp_error": "0", "max_absolute_error": "0",
            "max_relative_error_for_nonzero_reference": "0", "worst_ulp_case": None,
            "worst_relative_case": None, "zero_reference_nonzero_error_count": 0,
            "first_zero_reference_nonzero_error": None,
            "failures": [],
        }
    peaks: dict[str, tuple[Fraction, Fraction, Fraction]] = {
        family: (Fraction(0), Fraction(0), Fraction(0)) for family in FAMILIES
    }
    for index, ((family, request), line) in enumerate(zip(requests, lines[3:])):
        fields = line.split()
        if len(fields) != 9 or fields[0] != "R" or fields[1] != family:
            raise OracleError(f"request/reply mismatch at sample {index}: {line!r}")
        status = int(fields[2])
        operands = tuple(hexadecimal_to_fraction(value) for value in fields[3:])
        if len(operands) != 6:
            raise OracleError(f"missing operand in sample {index}")
        x0, y0, x1, y1, x, actual = operands
        exact = interpolation_exact(x0, y0, x1, y1, x)
        error = abs(actual - exact)
        unit = ulp_at(exact, formats[family])
        ulps = error / unit
        # Relative error is undefined for exact zero: do NOT misrepresent it
        # as a zero-error case. Record every such nonzero absolute discrepancy.
        relative = error / abs(exact) if exact else Fraction(0)
        scale = max(Fraction(1), abs(y0), abs(y1))
        # Broad, explicit PRELIMINARY sanity guard; not a promise of 32 ULP.
        # The tolerance is relative to endpoint SCALE, not to a potentially
        # nearly zero exact result. Catastrophic errors must not be tolerated.
        envelope = 32 * power_two(1 - formats[family].precision) * scale
        destination = totals[family]
        destination["samples"] += 1
        if status != 0 or error > envelope:
            destination["failure_count"] += 1
            if len(destination["failures"]) < 12:
                destination["failures"].append({
                    "index": index, "status": status, "request": list(request),
                    "actual": fields[8], "exact": scientific(exact),
                    "absolute_error": scientific(error),
                    "allowed_scale_envelope": scientific(envelope),
                })
        previous_ulp, previous_abs, previous_rel = peaks[family]
        if exact == 0 and error != 0:
            destination["zero_reference_nonzero_error_count"] += 1
            if destination["first_zero_reference_nonzero_error"] is None:
                destination["first_zero_reference_nonzero_error"] = {
                    "index": index, "request": list(request),
                    "native_inputs_and_output_hex": fields[3:],
                    "absolute_error": scientific(error),
                }

        # Keep complete reproducible evidence for the peak RELATIVE-error
        # input. The largest ULP error can occur on a different case, and the
        # scalar maximum alone gives no clue whether cancellation is involved.
        if exact != 0 and relative > previous_rel:
            cancellation = ordinate_cancellation_indicator(
                x0, y0, x1, y1, x, exact
            )
            destination["worst_relative_case"] = {
                "index": index,
                "request": list(request),
                "native_inputs_and_output_hex": fields[3:],
                "reference": scientific(exact),
                "absolute_error": scientific(error),
                "relative_error": scientific(relative),
                "ulp_error": scientific(ulps),
                "ordinate_cancellation_indicator": scientific(cancellation),
            }
        if ulps > previous_ulp:
            destination["worst_ulp_case"] = {
                "index": index, "request": list(request),
                "native_inputs_and_output_hex": fields[3:],
                "reference": scientific(exact),
                "absolute_error": scientific(error),
                "ulp_error": scientific(ulps),
            }
        peaks[family] = (
            max(previous_ulp, ulps), max(previous_abs, error),
            max(previous_rel, relative))

    for family in FAMILIES:
        ulps, absolute, relative = peaks[family]
        totals[family]["max_ulp_error"] = scientific(ulps)
        totals[family]["max_absolute_error"] = scientific(absolute)
        totals[family]["max_relative_error_for_nonzero_reference"] = scientific(relative)

    return {
        "report_schema_version": 2,
        "analysis_extension": "Drag-1b2b0 worst-relative and cancellation triage",
        "milestone": "Drag-1b2a independent rational interpolation accuracy characterization",
        "result": "PASS" if not any(t["failure_count"] for t in totals.values()) else "FAIL",
        "oracle": "Python Fraction of C hexadecimal native inputs, exact two-node line",
        "driver": str(driver), "random_seed": seed, "random_cases_per_family": count,
        "compiler_reported_formats": {family: formats[family]._asdict() for family in FAMILIES},
        "criteria": {
            "status": "BBTC_STATUS_SUCCESS (0) on valid interpolated queries",
            "scale_envelope": "absolute_error <= 32 * 2**(1-p) * max(1,abs(y0),abs(y1))",
            "note": "Preliminary sanity bound only; no universal ULP claim or correct-rounding guarantee",
        },
        "families": totals,
        "physically_qualified_models": 0,
        "production_drag_models_enabled": False,
    }


def main() -> int:
    """CLI for CTest and offline developer investigation."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--driver", type=Path, required=True)
    parser.add_argument("--cases", type=int, default=256)
    parser.add_argument("--seed", type=lambda s: int(s, 0), default=SEED)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    try:
        report = run(args.driver.resolve(), args.cases, args.seed)
    except (OracleError, OSError, ValueError, subprocess.CalledProcessError) as exc:
        print(f"Drag-1b2 oracle error: {exc}", file=sys.stderr)
        return 2
    body = json.dumps(report, indent=2, sort_keys=True) + "\n"
    if args.report is not None:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(body, encoding="utf-8")
    print(f"Drag-1b2 numerical accuracy: {report['result']}")
    for family, result in report["families"].items():
        print(f"  {family}: {result['samples']} cases; worst ULP "
              f"{result['max_ulp_error']}; scale-envelope faults "
              f"{result['failure_count']}")
    if report["result"] != "PASS":
        print(body)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
