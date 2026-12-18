#!/usr/bin/env python3
"""A1.3: audit representational error in lower-atmosphere oracle results.

This does not implement atmospheric physics and does not test BBTC production.
It consumes the independently generated EB5.2 A1 native reference inputs and
computes the nearest binary value to each high-precision *output* in the
corresponding target C floating-point family.

The script uses Python's Decimal for exact integer-ratio arithmetic. It never
converts oracle results to Python float, since that would silently demote
long-double results to binary64 and invalidate this audit.

All outputs tested here are strictly positive, finite and normal in the three
native C families recorded in precision_profile.csv. Non-normal values must
be covered by a separately reviewed numerical contract before use.

Use --write to create a new file; use --verify to regenerate and compare its
bytes without modifying any existing evidence. No network or external Python
packages are required.
"""
from __future__ import annotations

import argparse
import csv
import io
from dataclasses import dataclass
from decimal import Decimal, ROUND_HALF_EVEN, localcontext
from pathlib import Path

BASE = Path(__file__).resolve().parent
NATIVE = BASE.parent / 'EB5_2_A1_NATIVE_PRECISION_V1'
FAMILIES = ('float', 'double', 'long_double')
FIELDS = (
    ('kinetic_temperature_k', 'kinetic_temperature_k'),
    ('absolute_pressure_pa', 'absolute_pressure_pa'),
    ('air_density_kg_per_m3', 'air_density_kg_per_m3'),
    ('formal_speed_of_sound_m_per_s', 'formal_speed_of_sound_m_per_s'),
)
RESULT_COLUMNS = (
    'family', 'output', 'supported_vectors', 'max_rounding_error_ulp',
    'max_relative_rounding_error', 'worst_rounding_case_id',
    'worst_rounding_side', 'smallest_positive_reference',
)


@dataclass(frozen=True)
class BinaryFormat:
    """Minimal radix-two normal-number format; storage padding is irrelevant."""

    family: str
    precision_bits: int
    min_normal_exponent: int  # EMIN for value 2 ** EMIN
    max_normal_exponent: int  # EMAX for value < 2 ** (EMAX + 1)


def load_rows(path: Path) -> list[dict[str, str]]:
    """Load a UTF-8 CSV; reject missing files and duplicate/missing headers."""
    with path.open('r', newline='', encoding='utf-8') as handle:
        reader = csv.DictReader(handle)
        if not reader.fieldnames or len(reader.fieldnames) != len(set(reader.fieldnames)):
            raise ValueError(f'Invalid CSV headers: {path}')
        rows = list(reader)
        if any(None in row for row in rows):
            raise ValueError(f'Malformed CSV rows: {path}')
        return rows


def formats() -> dict[str, BinaryFormat]:
    """Use actual C runtime-recorded type properties, not assumed x86 formats."""
    profile = load_rows(NATIVE / 'precision_profile.csv')
    if [r['family'] for r in profile] != list(FAMILIES):
        raise ValueError('Floating family inventory changed')
    out = {}
    for row in profile:
        if int(row['radix']) != 2:
            raise ValueError(f"Unsupported radix for {row['family']}")
        bits = int(row['mantissa_digits'])
        if bits < 2:
            raise ValueError('Invalid significand width')
        out[row['family']] = BinaryFormat(
            row['family'], bits,
            int(row['min_exponent']) - 1,
            int(row['max_exponent']) - 1,
        )
    return out


def binary_floor_log2(value: Decimal) -> int:
    """Compute floor(log2(value)) using exact integers; no transcendental log.

    Decimal.as_integer_ratio() represents this finite positive Decimal as an
    exact rational. Bit lengths propose the binary exponent, then a single
    exact integer comparison corrects it if necessary.
    """
    if not value.is_finite() or value <= 0:
        raise ValueError('Expected finite positive Decimal')
    numerator, denominator = value.as_integer_ratio()
    exponent = numerator.bit_length() - denominator.bit_length()
    if exponent >= 0:
        less_than_power = numerator < (denominator << exponent)
    else:
        less_than_power = (numerator << (-exponent)) < denominator
    return exponent - int(less_than_power)


def exact_power_two(power: int) -> Decimal:
    """Build an exact decimal representation of an integral power of two."""
    if power >= 0:
        return Decimal(1 << power)
    # The identity 2^-n = 5^n * 10^-n is decimal-exact.
    n = -power
    return Decimal(5 ** n).scaleb(-n)


def round_to_binary(value: Decimal, fmt: BinaryFormat) -> tuple[Decimal, Decimal]:
    """Round a normal positive value to nearest, ties to even.

    Returns (rounded_value, spacing_at_input) using exact Decimal numbers.
    This is a representability calculation, not a simulation of C libm.
    """
    exponent = binary_floor_log2(value)
    if not (fmt.min_normal_exponent <= exponent <= fmt.max_normal_exponent):
        raise ValueError('Result is outside tested *normal* exponent domain')
    ulp = exact_power_two(exponent - fmt.precision_bits + 1)
    # Avoid implicit Decimal context rounding in the division; use a wide local
    # context, checked for suitability to all known oracle fields and families.
    with localcontext() as ctx:
        ctx.prec = 250
        integral = (value / ulp).to_integral_value(rounding=ROUND_HALF_EVEN)
        rounded = integral * ulp
    return rounded, ulp


def calculate() -> str:
    """Generate deterministic per-family/per-output representational budgets."""
    by_family = formats()
    reference = load_rows(NATIVE / 'native_reference.csv')
    if len(reference) != 414:
        raise ValueError('Unexpected native-reference inventory')
    if len({(r['case_id'], r['family'], r['side']) for r in reference}) != 414:
        raise ValueError('Duplicate native-reference key')
    if {r['family'] for r in reference} != set(FAMILIES):
        raise ValueError('Missing native family')
    output = []
    with localcontext() as ctx:
        ctx.prec = 250
        for family in FAMILIES:
            records = [r for r in reference if r['family'] == family]
            supported = [r for r in records if r['domain'] == 'supported']
            unsupported = [r for r in records if r['domain'] == 'outside_domain']
            if len(records) != 138 or len(supported) + len(unsupported) != 138:
                raise ValueError(f'Bad domain inventory for {family}')
            fmt = by_family[family]
            for output_name, field in FIELDS:
                worst_ulp = Decimal('-1')
                worst_rel = Decimal('-1')
                worst_case = ''
                worst_side = ''
                smallest = None
                for row in supported:
                    raw = row[field]
                    value = Decimal(raw)
                    if not value.is_finite() or value <= 0:
                        raise ValueError(f'Non-positive or nonfinite {field}: {row}')
                    nearest, ulp = round_to_binary(value, fmt)
                    difference = abs(value - nearest)
                    ulp_error = difference / ulp
                    relative_error = difference / value
                    if ulp_error > Decimal('0.5'):
                        raise AssertionError('Correct rounding exceeded half an ULP')
                    if ulp_error > worst_ulp:
                        worst_ulp = ulp_error
                        worst_case = row['case_id']
                        worst_side = row['side']
                    worst_rel = max(worst_rel, relative_error)
                    smallest = value if smallest is None else min(smallest, value)
                output.append({
                    'family': family,
                    'output': output_name,
                    'supported_vectors': str(len(supported)),
                    'max_rounding_error_ulp': f'{worst_ulp:.16E}',
                    'max_relative_rounding_error': f'{worst_rel:.16E}',
                    'worst_rounding_case_id': worst_case,
                    'worst_rounding_side': worst_side,
                    'smallest_positive_reference': f'{smallest:.16E}',
                })
    sink = io.StringIO(newline='')
    writer = csv.DictWriter(sink, fieldnames=RESULT_COLUMNS, lineterminator='\n')
    writer.writeheader()
    writer.writerows(output)
    return sink.getvalue()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--write', action='store_true', help='Create rounding_floor.csv; refuse overwrite')
    group.add_argument('--verify', action='store_true', help='Byte-verify existing rounding_floor.csv')
    args = parser.parse_args()
    result = calculate()
    target = BASE / 'rounding_floor.csv'
    if args.write:
        with target.open('x', encoding='utf-8', newline='') as handle:
            handle.write(result)
    elif target.read_bytes() != result.encode('utf-8'):
        raise RuntimeError('Rounding-floor data are not reproducible')
    print('PASS: 12 output-family rounding summaries from 404 supported native inputs')
    print('PASS: nearest-even quantization within half an ULP for all four outputs')
    if args.verify:
        print('PASS: rounding_floor.csv reproduced byte-for-byte')
    print('NOTE: This measures ONLY representational rounding, not libm or implementation accuracy')


if __name__ == '__main__':
    main()
