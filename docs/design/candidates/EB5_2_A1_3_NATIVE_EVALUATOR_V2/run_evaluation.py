#!/usr/bin/env python3
"""Compare two *unaccepted* C23 hydrostatic algorithms against the A1 Decimal oracle.

The Oracle/Native Precision repositories are inputs and MUST remain unchanged.
Every comparison uses a Decimal ideal computed at the exact native binary
*input* already recorded by A1.2. The numeric C experiment computes the four
output values independently (native exp/log1p and sqrt families).

The report is evidence for a later tolerance proposal, NOT an acceptance test
for production BBTC. It never edits the sealed code or downloads anything.
"""
from __future__ import annotations

import argparse
import csv
import importlib.util
import io
import shutil
import subprocess
import sys
from decimal import Decimal, localcontext
from pathlib import Path
from tempfile import TemporaryDirectory

BASE = Path(__file__).resolve().parent
PARENT = BASE.parent
NATIVE_DIR = PARENT / 'EB5_2_A1_NATIVE_PRECISION_V1'
REFERENCE_CSV = NATIVE_DIR / 'native_reference.csv'
PROFILE_CSV = NATIVE_DIR / 'precision_profile.csv'
STRATEGIES = ('log_ratio', 'boundary_bases')


def c_sources(strategy: str) -> tuple[Path, ...]:
    """Return only the shared protocol driver and a complete C-family variant.

    Each alternative builds into an isolated temporary executable. We do not
    link V1 or mix floating-family implementations from different strategies.
    """
    if strategy not in STRATEGIES:
        raise ValueError(f'Unknown scientific experiment {strategy!r}')
    return (
        BASE / 'evaluator_driver.c',
        BASE / strategy / 'evaluator_float.c',
        BASE / strategy / 'evaluator_double.c',
        BASE / strategy / 'evaluator_long_double.c',
    )
FIELDS = (
    ('kinetic_temperature_k', 'temperature_k'),
    ('absolute_pressure_pa', 'absolute_pressure_pa'),
    ('air_density_kg_per_m3', 'air_density_kg_per_m3'),
    ('formal_speed_of_sound_m_per_s', 'speed_of_sound_m_per_s'),
)
FAMILIES = ('float', 'double', 'long_double')
OPTIMIZATIONS = ('O0', 'O2')
SUMMARY_FIELDS = (
    'compiler', 'optimization', 'family', 'quantity', 'supported_cases',
    'maximum_relative_error', 'maximum_error_ulp', 'maximum_absolute_error',
    'worst_ulp_case', 'worst_ulp_side', 'worst_ulp_altitude_hex',
)


def require_existing_reference() -> tuple[list[dict[str, str]], dict[str, int]]:
    """Read prior validated research without regenerating or modifying it."""
    for path in (REFERENCE_CSV, PROFILE_CSV):
        if not path.is_file():
            raise RuntimeError(f'Missing previously verified native research: {path}')

    # The input CSV is versioned in Git, rather than being expected to match
    # a hardcoded local-machine byte sequence on unrelated architectures.
    with REFERENCE_CSV.open(newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    with PROFILE_CSV.open(newline='', encoding='utf-8') as f:
        profiles = list(csv.DictReader(f))
    if len(rows) != 414 or [r['family'] for r in profiles] != list(FAMILIES):
        raise RuntimeError('Unexpected scientific/native reference inventory')
    if sum(r['domain'] == 'supported' for r in rows) != 404:
        raise RuntimeError('Expected exactly 404 in-domain native input vectors')
    if len({(r['case_id'], r['family'], r['side']) for r in rows}) != 414:
        raise RuntimeError('Duplicate case/family/side tuple')
    precision = {r['family']: int(r['mantissa_digits']) for r in profiles}
    return rows, precision


def decimal_hex_decoder():
    """Load the A1.2 exact-hex decoder to avoid a second parsing convention."""
    module_path = NATIVE_DIR / 'run_native_precision.py'
    spec = importlib.util.spec_from_file_location('eb52_native_hex_decoder', module_path)
    if spec is None or spec.loader is None:
        raise RuntimeError('Cannot load verified native hexadecimal decoder')
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module.exact_decimal_from_hex


def ulp_of(output_hex: str, mantissa_bits: int) -> Decimal:
    """Return spacing at the reported normal positive C result.

    For x = C*2^e, floor(log2(x)) = bit_length(C)-1+e. This avoids
    logarithm-rounding mistakes near exact binary powers of two. All reference
    atmosphere outputs are positive normal scalars in our documented domain.
    """
    text = output_hex.lower()
    if not text.startswith('0x') or 'p' not in text:
        raise RuntimeError(f'Invalid numeric output: {output_hex!r}')
    digits, power = text[2:].split('p', 1)
    before, dot, after = digits.partition('.')
    coefficient = int(before + after, 16)
    if coefficient <= 0:
        raise RuntimeError('Expected positive nonzero atmosphere value')
    exponent = int(power) - 4 * len(after)
    binary_exponent = coefficient.bit_length() - 1 + exponent
    return Decimal(2) ** (binary_exponent + 1 - mantissa_bits)


def invoke_checked(args: list[str], stdin: str | None = None) -> str:
    result = subprocess.run(
        args, input=stdin, text=True, stdout=subprocess.PIPE,
        stderr=subprocess.PIPE, check=False,
    )
    if result.returncode:
        raise RuntimeError(
            f'Command failed (exit {result.returncode}): {args!r}\n'
            f'stdout:\n{result.stdout}\nstderr:\n{result.stderr}'
        )
    return result.stdout


def observed_runs(compilers: list[str], strategy: str) -> str:
    references, profile = require_existing_reference()
    convert_hex = decimal_hex_decoder()
    requests = ''.join(
        f"{case['family']}\t{case['exact_hex_altitude_m']}\n" for case in references
    )
    reports: list[dict[str, str]] = []
    supported_counts = {family: sum(
        r['family'] == family and r['domain'] == 'supported' for r in references
    ) for family in FAMILIES}

    for compiler in compilers:
        if shutil.which(compiler) is None:
            raise RuntimeError(f'Required compiler missing: {compiler}')
        for optimization in OPTIMIZATIONS:
            with TemporaryDirectory(prefix='eb52_a13_candidate_') as td:
                executable = str(Path(td) / 'a13_evaluator')
                flags = [
                    compiler, '-std=c23', f'-{optimization}', '-Wall', '-Wextra',
                    '-Wpedantic', '-Werror', '-fno-fast-math', '-ffp-contract=off',
                    '-I', str(BASE), *(str(source) for source in c_sources(strategy)),
                    '-lm', '-o', executable,
                ]
                invoke_checked(flags)
                invoke_checked([executable, '--selftest'])
                profile_lines = invoke_checked([executable, '--profile']).splitlines()
                current_profile = {}
                for line in profile_lines:
                    fields = line.split(',')
                    if len(fields) != 4 or fields[0] not in FAMILIES:
                        raise RuntimeError('Malformed C floating-point profile')
                    current_profile[fields[0]] = (int(fields[1]), int(fields[2]), int(fields[3]))
                with PROFILE_CSV.open(newline='', encoding='utf-8') as pf:
                    stored_profile = {
                        row['family']: (int(row['radix']), int(row['mantissa_digits']),
                                        int(row['storage_bytes'])) for row in csv.DictReader(pf)
                    }
                if current_profile != stored_profile:
                    raise RuntimeError('Compiler ABI differs from the native reference profile')
                output = invoke_checked([executable], stdin=requests)

            response_lines = output.splitlines()
            if len(response_lines) != len(references):
                raise RuntimeError(f'Expected 414 response lines, got {len(response_lines)}')
            measurements: dict[tuple[str, str], dict] = {}

            with localcontext() as context:
                context.prec = 95
                for case, response in zip(references, response_lines, strict=True):
                    values = response.split('\t')
                    if len(values) != 5:
                        raise RuntimeError('Malformed C evaluation result')
                    status = int(values[0])
                    supported = case['domain'] == 'supported'
                    if status != (0 if supported else 3):
                        raise RuntimeError(
                            f"Wrong status {status} for {case['case_id']}/"
                            f"{case['family']}/{case['side']}"
                        )
                    actuals = [convert_hex(x) for x in values[1:]]
                    if not supported:
                        if any(value != 0 for value in actuals):
                            raise RuntimeError('Failure did not produce exact zero values')
                        continue
                    family = case['family']
                    for (reference_column, name), actual, output_hex in zip(
                        FIELDS, actuals, values[1:], strict=True,
                    ):
                        expected = Decimal(case[reference_column])
                        if expected <= 0 or actual <= 0:
                            raise RuntimeError('Nonpositive reference or native result')
                        abs_err = abs(actual - expected)
                        rel_err = abs_err / abs(expected)
                        ulp_err = abs_err / ulp_of(output_hex, profile[family])
                        key = (family, name)
                        record = measurements.setdefault(key, {
                            'count': 0, 'max_rel': Decimal(0),
                            'max_abs': Decimal(0), 'max_ulp': Decimal(0),
                            'worst': ('', '', ''),
                        })
                        record['count'] += 1
                        record['max_rel'] = max(record['max_rel'], rel_err)
                        record['max_abs'] = max(record['max_abs'], abs_err)
                        if ulp_err > record['max_ulp']:
                            record['max_ulp'] = ulp_err
                            record['worst'] = (
                                case['case_id'], case['side'], case['exact_hex_altitude_m']
                            )
                        # Only a gross-discrepancy alarm: NOT the final BBTC
                        # acceptance tolerance. Well-formed runs should be far
                        # more accurate than this deliberately loose safeguard.
                        if rel_err > Decimal('0.001'):
                            raise RuntimeError(
                                f'Gross numerical discrepancy: {compiler} {optimization} '
                                f'{family} {name} at {case["case_id"]}'
                            )

                for family in FAMILIES:
                    for _, quantity in FIELDS:
                        rec = measurements.get((family, quantity))
                        if rec is None or rec['count'] != supported_counts[family]:
                            raise RuntimeError(f'Missing measurements: {family} {quantity}')
                        case_id, side, altitude = rec['worst']
                        reports.append({
                            'compiler': compiler,
                            'optimization': optimization,
                            'family': family,
                            'quantity': quantity,
                            'supported_cases': str(rec['count']),
                            'maximum_relative_error': format(rec['max_rel'], '.12E'),
                            'maximum_error_ulp': format(rec['max_ulp'], '.12E'),
                            'maximum_absolute_error': format(rec['max_abs'], '.12E'),
                            'worst_ulp_case': case_id,
                            'worst_ulp_side': side,
                            'worst_ulp_altitude_hex': altitude,
                        })
            print(
                f'PASS: {strategy} {compiler} -{optimization}: 414 statuses; '
                f'404 supported cases and 4 native outputs per case'
            )

    buffer = io.StringIO(newline='')
    writer = csv.DictWriter(buffer, fieldnames=SUMMARY_FIELDS, lineterminator='\n')
    writer.writeheader()
    writer.writerows(reports)
    return buffer.getvalue()


def main() -> None:
    """Generate/verify both scientific experiments without touching V1.

    --write creates reports exclusively and fails if either already exists.
    --verify recomputes both reports and requires exact byte equality. This
    preserves original native-family output and comparison semantics.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    operation = parser.add_mutually_exclusive_group(required=True)
    operation.add_argument('--write', action='store_true', help='write both reports, refusing overwrite')
    operation.add_argument('--verify', action='store_true', help='reproduce both native reports')
    parser.add_argument('--compilers', nargs='+', default=['gcc', 'clang'])
    args = parser.parse_args()

    paths = [BASE / f'{strategy}_report.csv' for strategy in STRATEGIES]
    if args.write and any(p.exists() for p in paths):
        raise RuntimeError('Refusing to overwrite existing experiment report(s)')

    for strategy, path in zip(STRATEGIES, paths, strict=True):
        data = observed_runs(args.compilers, strategy)
        if args.write:
            with path.open('x', encoding='utf-8', newline='') as file:
                file.write(data)
        elif not path.is_file() or path.read_bytes() != data.encode('utf-8'):
            raise RuntimeError(f'Numerical report not reproducible: {path}')
        records = list(csv.DictReader(io.StringIO(data)))
        print(f'PASS: {strategy}: {len(records)} compiler/optimization/family/output summaries')
        for family in FAMILIES:
            subset = [Decimal(r['maximum_error_ulp']) for r in records if r['family'] == family]
            print(f'OBSERVED: {strategy} {family} maximum {max(subset):.4f} ULP')

    print('NOTE: Candidate measurements, not accepted BBTC error tolerances')


if __name__ == '__main__':
    main()
