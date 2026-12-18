#!/usr/bin/env python3
"""Compare candidate V2 atmospheric algorithms with the preserved V1 report.

This comparison is deliberately observational. Each row compares the maximum
observed ULP error for one compiler, optimization, native family, and physical
output. The worst-case altitude can differ between algorithms; therefore these
rows do NOT claim pointwise improvement. The previous V1 report is read only.

The independent A1 Decimal oracle supplies the expected output values to the
separate C-evaluation harness. This tool merely compares its already-recorded
summary values; it does not invent or re-estimate scientific reference data.
"""

from __future__ import annotations
import argparse
import csv
import io
from decimal import Decimal
from pathlib import Path

BASE = Path(__file__).resolve().parent
V1 = BASE.parent / 'EB5_2_A1_3_NATIVE_EVALUATOR_V1' / 'numerical_report.csv'
ALTERNATIVES = ('log_ratio', 'boundary_bases')
KEY = ('compiler', 'optimization', 'family', 'quantity')
FIELDS = (*KEY, 'strategy', 'baseline_maximum_ulp', 'candidate_maximum_ulp',
          'candidate_minus_v1_ulp', 'classification', 'v1_worst_case',
          'candidate_worst_case')


def read_report(path: Path) -> dict[tuple[str, ...], dict[str, str]]:
    """Require a complete, nonduplicated 48-row numerical report."""
    if not path.is_file():
        raise RuntimeError(f'Missing source report: {path}')
    with path.open(newline='', encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) != 48:
        raise RuntimeError(f'Incorrect report cardinality in {path}: {len(rows)}')
    expected_families = {'float', 'double', 'long_double'}
    expected_quantities = {'temperature_k', 'absolute_pressure_pa',
                           'air_density_kg_per_m3', 'speed_of_sound_m_per_s'}
    expected_keys = {(cc, oo, family, quantity)
                     for cc in ('gcc', 'clang')
                     for oo in ('O0', 'O2')
                     for family in expected_families
                     for quantity in expected_quantities}
    keys = [tuple(row[k] for k in KEY) for row in rows]
    if set(keys) != expected_keys or len(keys) != len(set(keys)):
        raise RuntimeError(f'Unexpected or duplicate compiler/family/quantity rows in {path}')
    for row in rows:
        if int(row['supported_cases']) not in (134, 135):
            raise RuntimeError(f'Unexpected supported-case count in {path}')
        if any(Decimal(row[col]) < 0 for col in
               ('maximum_error_ulp', 'maximum_relative_error', 'maximum_absolute_error')):
            raise RuntimeError(f'Negative numerical error in {path}')
    return dict(zip(keys, rows, strict=True))


def generate_report() -> str:
    """Describe changes in maxima without establishing tolerance acceptance."""
    baseline = read_report(V1)
    out = io.StringIO(newline='')
    writer = csv.DictWriter(out, fieldnames=FIELDS, lineterminator='\n')
    writer.writeheader()
    for strategy in ALTERNATIVES:
        candidate = read_report(BASE / f'{strategy}_report.csv')
        for key in sorted(baseline):
            before = Decimal(baseline[key]['maximum_error_ulp'])
            after = Decimal(candidate[key]['maximum_error_ulp'])
            difference = after - before
            writer.writerow(dict(zip(KEY, key, strict=True)) | {
                'strategy': strategy,
                'baseline_maximum_ulp': str(before),
                'candidate_maximum_ulp': str(after),
                'candidate_minus_v1_ulp': str(difference),
                'classification': 'improved' if difference < 0 else
                                  'regressed' if difference > 0 else 'unchanged',
                'v1_worst_case': baseline[key]['worst_ulp_case'],
                'candidate_worst_case': candidate[key]['worst_ulp_case'],
            })
    return out.getvalue()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('--write', action='store_true')
    modes.add_argument('--verify', action='store_true')
    args = parser.parse_args()
    report = generate_report()
    path = BASE / 'comparison_report.csv'
    if args.write:
        with path.open('x', encoding='utf-8', newline='') as f:
            f.write(report)
    elif not path.is_file() or path.read_bytes() != report.encode('utf-8'):
        raise RuntimeError('Comparison report did not reproduce byte-for-byte')
    rows = list(csv.DictReader(io.StringIO(report)))
    assert len(rows) == 96
    for strategy in ALTERNATIVES:
        group = [row for row in rows if row['strategy'] == strategy]
        improved = sum(row['classification'] == 'improved' for row in group)
        regressed = sum(row['classification'] == 'regressed' for row in group)
        unchanged = sum(row['classification'] == 'unchanged' for row in group)
        print(f'OBSERVED: {strategy}: {improved} improved, {regressed} regressed, '
              f'{unchanged} unchanged maxima (of 48 configuration/quantity rows)')
    print('PASS: reproducible 96-row comparison of source-derived experimental results')
    print('NOTE: Not a production accuracy guarantee or a scientific-data uncertainty bound')


if __name__ == '__main__':
    main()
