#!/usr/bin/env python3
"""Audit exact USSA76 lower-atmosphere geopotential layer transitions.

Scientific definition: the historical constant R_e = 6,356,766 metres and
geopotential bases H_b = (11,20,32,47,51,71) km are treated as exact nominal
Decimal integers for this experiment. For a native input z expressed as an
EXACT hexadecimal binary floating-point value, the mathematically intended
layer is selected by rational comparison with

    z_b = R_e H_b / (R_e - H_b).

Consequently the first representable native z >= this rational boundary is
THE precise per-family transition. This convention is proposed for EB5.2;
it is not claimed to have been mandated by the USSA76 publication.

Neither the reference-layer decision nor the boundary thresholds are
calculated using a native float or Python binary64. Native arithmetic is
consulted only for diagnosing the legacy rounded-geopotential decision.
All C probes are temporary binaries; existing evaluator sources are not edited.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import io
import shutil
import subprocess
from decimal import Decimal, localcontext
from fractions import Fraction
from pathlib import Path
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
STRESS = HERE.parent / 'EB5_2_A1_3_STRESS_V1' / 'stress_reference.csv'
SOURCE = HERE / 'boundary_probe.c'
# Verified exact input set from the published expanded-stress checkpoint.
# This hash pins evidence to the intended immutable 9,300-input baseline.
STRESS_SHA256 = '25209ef7dbbefae1c0c7e63b02c9b2ad58f0b4b6e4f18bd133b6facc2c06dfa5'
R = 6_356_766
BASES = (11_000, 20_000, 32_000, 47_000, 51_000, 71_000)
FAMILIES = ('float', 'double', 'long_double')
OFFSETS = (-4, -2, -1, 0, 1, 2, 4)
OUTPUTS = ('boundary_cases.csv', 'boundary_thresholds.csv', 'stress_layer_summary.csv')


def decode_hex(raw: str) -> Fraction:
    """Decode C99/C23 %a/%La exactly, including subnormals and signed zero.

    Avoid float.fromhex(): that first converts to Python binary64 and would
    silently destroy the low bits of x87 80-bit and binary128 long double.
    """
    s = raw.strip().lower()
    sign = -1 if s.startswith('-') else 1
    s = s.lstrip('+-')
    if not s.startswith('0x') or 'p' not in s:
        raise ValueError(f'Not a hexadecimal floating value: {raw}')
    mantissa, exp = s[2:].split('p', 1)
    before, dot, after = mantissa.partition('.')
    if not before or not all(x in '0123456789abcdef' for x in before + after):
        raise ValueError(f'Invalid hexadecimal mantissa: {raw}')
    numerator = int(before + after, 16) * sign
    binary_exponent = int(exp) - 4 * len(after)
    return (Fraction(numerator << binary_exponent)
            if binary_exponent >= 0 else
            Fraction(numerator, 1 << (-binary_exponent)))


def encode_hex(value: Fraction) -> str:
    """Create exact C99 hex syntax for a binary rational, without rounding."""
    if value == 0:
        return '0x0p+0'
    negative = value < 0
    value = abs(value)
    denominator = value.denominator
    if denominator & (denominator - 1):
        raise ValueError('Binary fraction must have power-of-two denominator')
    shift = denominator.bit_length() - 1
    return ('-' if negative else '') + f'0x{value.numerator:x}p-{shift}'


def floor_log2_positive(value: Fraction) -> int:
    """Return exact floor(log2(value)) without using logarithms or floats."""
    if value <= 0:
        raise ValueError('Exponent requires strictly positive value')
    p = value.numerator.bit_length() - value.denominator.bit_length()
    if value < (Fraction(1 << p) if p >= 0 else Fraction(1, 1 << (-p))):
        p -= 1
    return p


def ulp(value: Fraction, mantissa_bits: int) -> Fraction:
    """Spacing between normal binary values at this magnitude."""
    e = floor_log2_positive(value) - (mantissa_bits - 1)
    return Fraction(1 << e) if e >= 0 else Fraction(1, 1 << (-e))


def exact_layer(z: Fraction) -> int:
    """Select the mathematically intended layer for the exact native input."""
    if z < 0 or z > 86_000:
        return -1
    layer = 0
    for i, h in enumerate(BASES, start=1):
        if z >= Fraction(R * h, R - h):
            layer = i
    return layer


def read_stress():
    """Load the earlier immutable stress-input set without regenerating it."""
    if not STRESS.is_file():
        raise RuntimeError(f'Missing committed stress reference: {STRESS}')
    if hashlib.sha256(STRESS.read_bytes()).hexdigest() != STRESS_SHA256:
        raise RuntimeError('The committed stress-reference SHA256 has changed')
    with STRESS.open(newline='', encoding='utf-8') as fp:
        rows = list(csv.DictReader(fp))
    if len(rows) != 9_300:
        raise RuntimeError('Stress reference inventory was changed')
    if sum(row['domain'] == 'supported' for row in rows) != 9_282:
        raise RuntimeError('Unexpected supported stress inventory')
    return rows


def run_checked(argv, *, data='') -> str:
    """Execute a local tool, preserving stderr when a diagnostic fails."""
    r = subprocess.run(argv, input=data, capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(f'Command {argv!r} failed ({r.returncode}):\n{r.stderr}\n{r.stdout}')
    return r.stdout


def scan(executable: Path, requests):
    """Return native conversion/selection records preserving input ordering."""
    lines = ''.join(f'{family}\t{number}\n' for family, number in requests)
    output = run_checked([str(executable)], data=lines)
    result = []
    for line in output.splitlines():
        family, z, h, layer = line.split('\t')
        result.append((family, z, h, int(layer)))
    if len(result) != len(requests):
        raise RuntimeError('C native probe truncated its outputs')
    if any(x[0] != y[0] for x, y in zip(result, requests)):
        raise RuntimeError('Native floating-family order changed')
    return result


def profile(executable: Path) -> dict[str, int]:
    """Require binary native types; do not assume long double is binary128."""
    lines = run_checked([str(executable), '--profile']).splitlines()
    if len(lines) != 3:
        raise RuntimeError('Native profile must contain exactly three families')
    result = {}
    for line in lines:
        family, radix, digits, storage = line.split(',')
        if family not in FAMILIES or int(radix) != 2 or int(digits) < 24:
            raise RuntimeError(f'Unsupported native floating-point representation: {line}')
        if family in result or int(storage) <= 0:
            raise RuntimeError('Malformed or duplicate native family')
        result[family] = int(digits)
    return result


def create_probe_build(directory: Path, compiler: str, optimization: str) -> Path:
    """Compile exactly the boundary audit, never BBTC production sources."""
    executable = directory / f'probe_{compiler}_{optimization}'
    run_checked([compiler, '-std=c23', f'-{optimization}', '-Wall', '-Wextra',
                 '-Wpedantic', '-Werror', '-fno-fast-math', '-ffp-contract=off',
                 str(SOURCE), '-lm', '-o', str(executable)])
    return executable


def csv_text(columns, rows) -> str:
    buf = io.StringIO(newline='')
    writer = csv.writer(buf, lineterminator='\n')
    writer.writerow(columns)
    writer.writerows(rows)
    return buf.getvalue()


def calculate() -> dict[str, str]:
    """Generate deterministic threshold, boundary, and full-stress reports.

    This is an experiment on the *decision rule*, not an accuracy or
    performance claim for the production atmosphere evaluator. The C program
    implements the historical native-H comparison, while Fraction gives the
    exact mathematical layer for the identical binary input. An exact native
    threshold is checked against all 9,300 stress inputs, independently.
    """
    if not shutil.which('gcc') or not shutil.which('clang'):
        raise RuntimeError('Both GCC and Clang are required by this experiment')
    stress = read_stress()
    outputs = {}
    stress_summary = []
    baseline_thresholds = None
    baseline_cases = None
    with TemporaryDirectory(prefix='eb52_boundary_audit_') as tmp:
        temp = Path(tmp)
        for compiler in ('gcc', 'clang'):
            for opt in ('O0', 'O2'):
                executable = create_probe_build(temp, compiler, opt)
                bits = profile(executable)
                seeds = []
                source_keys = []
                for family in FAMILIES:
                    for h in BASES:
                        exact = Fraction(R * h, R - h)
                        with localcontext() as ctx:
                            ctx.prec = 135
                            decimal_seed = format(Decimal(exact.numerator) /
                                                  Decimal(exact.denominator), 'f')
                        seeds.append((family, decimal_seed))
                        source_keys.append((family, h, exact))
                centers = scan(executable, seeds)
                boundary_requests = []
                boundary_keys = []
                for (family, h, exact), (_, center_hex, _, _) in zip(source_keys, centers):
                    center = decode_hex(center_hex)
                    spacing = ulp(center, bits[family])
                    # None of the six USSA76 geometric boundaries is near a
                    # binary exponent transition. Explicitly verify that
                    # the normal ULP spacing remains unchanged here.
                    for offset in OFFSETS:
                        binary_value = center + offset * spacing
                        if ulp(binary_value, bits[family]) != spacing:
                            raise RuntimeError('Boundary lies across a ULP binade')
                        boundary_keys.append((family, h, offset, exact, binary_value))
                        boundary_requests.append((family, encode_hex(binary_value)))
                measured = scan(executable, boundary_requests)
                current_cases = []
                current_thresholds = []
                for (family, h, offset, exact, binary_value), (_, actual_hex, native_h_hex, native_layer) in zip(boundary_keys, measured):
                    if decode_hex(actual_hex) != binary_value:
                        raise RuntimeError('C native parser changed an exact binary seed')
                    ideal = exact_layer(binary_value)
                    current_cases.append((family, h, offset, actual_hex,
                                          ideal, native_layer, int(ideal != native_layer), native_h_hex))
                for family in FAMILIES:
                    for h in BASES:
                        group = [r for r in current_cases if r[0] == family and r[1] == h]
                        exact = Fraction(R * h, R - h)
                        greater_equal = [r for r in group if decode_hex(r[3]) >= exact]
                        if not greater_equal:
                            raise RuntimeError('Threshold not covered by the neighbor scan')
                        transition = min(greater_equal, key=lambda row: decode_hex(row[3]))
                        threshold = decode_hex(transition[3])
                        below = threshold - ulp(threshold, bits[family])
                        if below >= exact or threshold < exact:
                            raise RuntimeError('Not the first native value on/above exact boundary')
                        # The threshold is a source-derived, per-format C23
                        # hexadecimal literal, NOT a universal physical constant.
                        current_thresholds.append((family, h, bits[family],
                                                   str(exact.numerator), str(exact.denominator),
                                                   transition[3], encode_hex(below),
                                                   sum(x[6] for x in group)))
                if baseline_thresholds is None:
                    baseline_thresholds = current_thresholds
                    baseline_cases = current_cases
                elif current_thresholds != baseline_thresholds or current_cases != baseline_cases:
                    raise RuntimeError('Native boundary results differ across compiler/optimization builds')
                # Compare every existing stress input against the independently
                # obtained threshold rule. This catches errors away from the
                # six special geometric boundary samples.
                stress_requests = [(r['family'], r['exact_hex_altitude_m']) for r in stress]
                stress_measurements = scan(executable, stress_requests)
                per_family = {family: [0, 0, '', '', 0] for family in FAMILIES}
                threshold_map = {(r[0], r[1]): decode_hex(r[5])
                                 for r in current_thresholds}
                for original, (family, zhex, _, selected) in zip(stress, stress_measurements):
                    z = decode_hex(zhex)
                    if z != decode_hex(original['exact_hex_altitude_m']):
                        raise RuntimeError('Stress input silently changed by native parsing')
                    ideal = exact_layer(z)
                    specified_domain = 'supported' if ideal != -1 else 'outside_domain'
                    if specified_domain != original['domain']:
                        raise RuntimeError('Independent domain comparison disagrees with stress oracle')
                    by_threshold = -1 if ideal == -1 else sum(
                        z >= threshold_map[(family, h)] for h in BASES)
                    if by_threshold != ideal:
                        raise RuntimeError('Ceiling boundary thresholds failed an exact stress input')
                    stats = per_family[family]
                    stats[0] += 1
                    stats[1] += int(ideal != selected)
                    if ideal != selected and not stats[2]:
                        stats[2], stats[3] = original['case_id'], zhex
                    stats[4] += int(ideal != -1)
                for family, stats in per_family.items():
                    if stats[0] != 3_100 or stats[4] < 3_000:
                        raise RuntimeError('Incomplete native stress coverage')
                    stress_summary.append((compiler, opt, family, *stats))
                print(f'PASS: {compiler} -{opt}: 126 exact boundary neighbors, '
                      '9300 stress inputs, threshold rule agrees with exact rational layer')
    outputs['boundary_thresholds.csv'] = csv_text(
        ('family', 'geopotential_boundary_m', 'mantissa_bits', 'geometric_numerator',
         'geometric_denominator', 'first_native_geometric_hex_on_or_above',
         'immediate_predecessor_hex', 'native_H_misclassifications_within_7_neighbors'),
        baseline_thresholds)
    outputs['boundary_cases.csv'] = csv_text(
        ('family', 'geopotential_boundary_m', 'offset_from_rounded_geometric_seed',
         'exact_hex_geometric_m', 'ideal_layer', 'native_H_layer',
         'native_H_mismatch', 'rounded_native_H_hex_m'), baseline_cases)
    outputs['stress_layer_summary.csv'] = csv_text(
        ('compiler', 'optimization', 'family', 'vectors', 'native_H_mismatches',
         'first_mismatch_case', 'first_mismatch_hex', 'supported_vectors'), stress_summary)
    return outputs


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--write', action='store_true', help='write deterministic CSV evidence')
    group.add_argument('--verify', action='store_true', help='compare evidence byte-for-byte')
    args = parser.parse_args()
    reports = calculate()
    for filename, text in reports.items():
        destination = HERE / filename
        if args.write:
            destination.write_text(text, encoding='utf-8', newline='')
        else:
            if not destination.is_file() or destination.read_bytes() != text.encode('utf-8'):
                raise RuntimeError(f'Boundary report differs from regenerated evidence: {filename}')
        print(f'PASS: {filename}: {len(text.splitlines())-1} data rows')
    print('PASS: exact mathematical threshold semantics are reproducible')
    print('NOTE: no production tolerance or public API contract accepted')


if __name__ == '__main__':
    main()
