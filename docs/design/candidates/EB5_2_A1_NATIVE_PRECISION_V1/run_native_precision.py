#!/usr/bin/env python3
"""Generate architecture-specific native-altitude boundary reference vectors.

The authoritative physics comes solely from the independently prepared A1
Decimal oracle one directory above this package. This C23 preflight obtains
real floating-point *inputs*, not simulated native outputs. Decimal then
calculates mathematically ideal reference states at each exact binary input.

NO production BBTC code is compiled or imported. NO numerical C tolerance is
frozen here. Running this script cannot attest to scientific accuracy above
86 km or to native implementation accuracy for thermodynamic equations.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import importlib.util
import io
import re
import subprocess
import sys
from decimal import Decimal, localcontext
from pathlib import Path
from tempfile import TemporaryDirectory

BASE = Path(__file__).resolve().parent
ORACLE_DIR = BASE.parent / 'EB5_2_A1_ORACLE_V1'
C_PROBE = BASE / 'native_precision_probe.c'
HEX_PATTERN = re.compile(r'^([+-]?)0x([0-9a-f]+)(?:\.([0-9a-f]+))?p([+-]?\d+)$', re.IGNORECASE)
FAMILIES = ('float', 'double', 'long_double')
SIDES = ('below', 'at', 'above')

REFERENCE_FIELDS = (
    'case_id', 'family', 'side', 'native_decimal_altitude_m',
    'exact_hex_altitude_m', 'domain', 'layer_index',
    'molecular_temperature_k', 'kinetic_temperature_k',
    'absolute_pressure_pa', 'air_density_kg_per_m3',
    'formal_speed_of_sound_m_per_s',
)


def require_verified_oracle():
    """Recheck existing A1 file hashes before consuming source definitions."""
    sums = ORACLE_DIR / 'SHA256SUMS'
    if not sums.is_file():
        raise RuntimeError('Existing A1 oracle directory or checksums missing')
    for line in sums.read_text(encoding='utf-8').splitlines():
        if not line.strip():
            continue
        digest, name = line.split(maxsplit=1)
        name = name.lstrip('*')
        path = ORACLE_DIR / name
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise RuntimeError(f'A1 oracle checksum failed: {name}')

    origin = ORACLE_DIR / 'generate_oracle.py'
    spec = importlib.util.spec_from_file_location('independent_a1_oracle', origin)
    if spec is None or spec.loader is None:
        raise RuntimeError('Unable to load existing independent A1 oracle')
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def exact_decimal_from_hex(value: str) -> Decimal:
    """Reconstruct any native C hexadecimal floating value without binary64.

    The mantissa is an integer in base 16, scaled by 2 raised to the explicit
    binary exponent minus four times the fractional hexadecimal digit count.
    This works for common 64-, 80-, and 128-bit significand formats without
    assuming that Python's float matches C's long double.
    """
    match = HEX_PATTERN.fullmatch(value)
    if match is None:
        raise RuntimeError(f'Unsupported finite C hexadecimal float: {value!r}')
    sign, integer, fraction, exp = match.groups()
    fraction = fraction or ''
    coefficient = int(integer + fraction, 16)
    exponent = int(exp) - 4 * len(fraction)
    with localcontext() as ctx:
        ctx.prec = 90
        result = Decimal(coefficient) * (Decimal(2) ** exponent)
        return -result if sign == '-' else result


def parse_csv(text: str):
    return list(csv.DictReader(io.StringIO(text)))


def run_checked(command: list[str]) -> str:
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    if result.returncode:
        raise RuntimeError(
            f'Command failed ({result.returncode}): {command}\n'
            f'{result.stdout}\n{result.stderr}'
        )
    return result.stdout


def stringify(value: Decimal) -> str:
    """Print more digits than required for IEEE binary128 roundtrip."""
    return format(value, '.42E')


def write_csv(fieldnames, rows) -> str:
    buffer = io.StringIO(newline='')
    writer = csv.DictWriter(buffer, fieldnames=fieldnames, lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    return buffer.getvalue()


def generate(compiler: str) -> tuple[str, str, int]:
    oracle = require_verified_oracle()
    cases = oracle.create_cases()
    if len(cases) != 46:
        raise RuntimeError(f'Unexpected oracle case count: {len(cases)}')

    with TemporaryDirectory(prefix='eb5_2_a1_native_') as temp:
        executable = str(Path(temp) / 'native_precision_probe')
        run_checked([compiler, '-std=c23', '-O0', '-Wall', '-Wextra',
                     '-Wpedantic', '-Werror', str(C_PROBE), '-lm', '-o', executable])
        precision_profile = run_checked([executable, '--info'])
        profile = parse_csv(precision_profile)
        if [row['family'] for row in profile] != list(FAMILIES):
            raise RuntimeError('Unexpected compiler floating-point family profiles')

        results = []
        for case_id, reference_altitude, case_kind, source_basis in cases:
            if not re.fullmatch(r'[A-Za-z0-9_]+', case_id):
                raise RuntimeError('Unsafe source case identifier')
            raw = run_checked([executable, case_id, str(reference_altitude)])
            samples = parse_csv(raw)
            if len(samples) != 9:
                raise RuntimeError(f'Expected nine native neighbors for {case_id}')
            expected_order = [(family, side) for family in FAMILIES for side in SIDES]
            if [(r['family'], r['side']) for r in samples] != expected_order:
                raise RuntimeError(f'Unexpected family/neighbor order: {case_id}')

            for family in FAMILIES:
                family_samples = [r for r in samples if r['family'] == family]
                neighbors = [exact_decimal_from_hex(r['exact_hex_altitude_m'])
                             for r in family_samples]
                if not (neighbors[0] < neighbors[1] < neighbors[2]):
                    raise RuntimeError(f'Broken nextafter monotonicity: {case_id}/{family}')

            for sample in samples:
                exact = exact_decimal_from_hex(sample['exact_hex_altitude_m'])
                fields = {
                    'case_id': case_id, 'family': sample['family'],
                    'side': sample['side'],
                    'native_decimal_altitude_m': sample['decimal_altitude_m'],
                    'exact_hex_altitude_m': sample['exact_hex_altitude_m'],
                    'domain': 'supported' if Decimal(0) <= exact <= Decimal(86000)
                                             else 'outside_domain',
                    'layer_index': '',
                    'molecular_temperature_k': '',
                    'kinetic_temperature_k': '',
                    'absolute_pressure_pa': '',
                    'air_density_kg_per_m3': '',
                    'formal_speed_of_sound_m_per_s': '',
                }
                if fields['domain'] == 'supported':
                    state = oracle.evaluate_lower(exact)
                    fields.update({
                        'layer_index': state.layer_index,
                        'molecular_temperature_k': stringify(state.molecular_temperature_k),
                        'kinetic_temperature_k': stringify(state.kinetic_temperature_k),
                        'absolute_pressure_pa': stringify(state.pressure_pa),
                        'air_density_kg_per_m3': stringify(state.density_kg_per_m3),
                        'formal_speed_of_sound_m_per_s': stringify(state.formal_speed_of_sound_m_per_s),
                    })
                results.append(fields)

    if len(results) != 46 * 3 * 3:
        raise RuntimeError('Native reference row count mismatch')
    counts = {family: 0 for family in FAMILIES}
    for record in results:
        counts[record['family']] += 1
    if any(count != 46 * 3 for count in counts.values()):
        raise RuntimeError('Missing native family coverage')

    return precision_profile, write_csv(REFERENCE_FIELDS, results), len(results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    choice = parser.add_mutually_exclusive_group(required=True)
    choice.add_argument('--write', action='store_true', help='create new local CSV outputs only')
    choice.add_argument('--verify', action='store_true', help='compare outputs byte-for-byte')
    parser.add_argument('--compiler', default='cc', help='trusted local C23 compiler (default: cc)')
    args = parser.parse_args()

    profile, native, count = generate(args.compiler)
    files = {
        BASE / 'precision_profile.csv': profile,
        BASE / 'native_reference.csv': native,
    }
    if args.write:
        if any(path.exists() for path in files):
            parser.error('Output already exists; use --verify, do not overwrite evidence')
        for path, data in files.items():
            with path.open('x', encoding='utf-8', newline='') as out:
                out.write(data)
    else:
        for path, data in files.items():
            if not path.is_file() or path.read_bytes() != data.encode('utf-8'):
                raise RuntimeError(f'FAIL: native reference output changed: {path.name}')

    print(f'PASS: {count} native altitude vectors from 46 A1 cases across 3 C floating families')
    print('PASS: 3-way native nextafter ordering, exact hexadecimal reconstruction')
    print('PASS: A1 physics independently evaluated at each exact native binary altitude')
    print('PASS: no BBTC production code, network access, or external Python packages')
    if args.verify:
        print('PASS: precision_profile.csv and native_reference.csv reproduced byte-for-byte')
    print('NOTE: Native atmospheric implementation tolerances are NOT yet accepted')


if __name__ == '__main__':
    main()
