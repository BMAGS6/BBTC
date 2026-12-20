#!/usr/bin/env python3
"""Reproducible, nonproduction C23 A1.3 correction experiment.

Purpose
-------
Compare two independently reviewed variants of the V2 fixed-layer-base
standard-atmosphere evaluator against the *existing* 9,300-vector scientific
reference. The independent oracle is not recomputed from the C evaluator:

    threshold_only: exact-input layer selection, original H(z) - H_base.
    threshold_fma: exact-input selection, FMA evaluation of local H - H_base.

Both use the original V2 fixed source-derived pressure/temperature bases.
Every tested C configuration is compiled under GCC/Clang and -O0/-O2 with
strict warnings and no fast-math / implicit FP contraction. The driver checks
status codes and exact-zero error outputs. Comparisons report independent
pointwise errors; no thresholds are retrospectively declared acceptable.

Additionally evaluate the 18 exact native (predecessor, first-on-or-above)
transition pairs and report upward steps separately from the physical oracle
change. A mathematically declining pressure/density is NOT equivalent to a
guarantee of perfectly monotone rounded outputs, so upward steps are reported
as review blockers rather than suppressed or clamped.

All original source packages are integrity-checked before use. Compiler ABIs
must match the native profile (24/53/64 binary significand bits) that the
experimental threshold tables were generated and mathematically proved for.
Output files are created exclusively (--write), or verified byte-for-byte
(--verify). No BBTC library is built or modified, and no network is used.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import importlib.util
import io
import os
import sys
from collections import defaultdict
from decimal import Decimal, localcontext
from pathlib import Path
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get('A13_BASELINE_ROOT', str(HERE.parent)))
STRESS = ROOT / 'EB5_2_A1_3_STRESS_V1'
V2 = ROOT / 'EB5_2_A1_3_NATIVE_EVALUATOR_V2'
BOUNDARY = ROOT / 'EB5_2_A1_3_BOUNDARY_RULE_V1'
CONTINUITY = ROOT / 'EB5_2_A1_3_CONTINUITY_V1'
NATIVE = ROOT / 'EB5_2_A1_NATIVE_PRECISION_V1'
ORACLE = ROOT / 'EB5_2_A1_ORACLE_V1'
FAMILIES = ('float', 'double', 'long_double')
METHODS = ('threshold_only', 'threshold_fma')
COMPILERS = ('gcc', 'clang')
OPTIMIZATIONS = ('O0', 'O2')
FIELDS = (
    ('kinetic_temperature_k', 'temperature_k'),
    ('absolute_pressure_pa', 'absolute_pressure_pa'),
    ('air_density_kg_per_m3', 'air_density_kg_per_m3'),
    ('formal_speed_of_sound_m_per_s', 'speed_of_sound_m_per_s'),
)
SUMMARY_FIELDS = (
    'method', 'compiler', 'optimization', 'family', 'quantity', 'supported_count',
    'maximum_relative_error', 'maximum_error_ulp', 'previous_fixed_base_max_ulp',
    'worst_case_id', 'worst_offset', 'worst_altitude_hex',
)
PAIR_FIELDS = ('compiler', 'optimization', 'family', 'quantity', 'compared',
               'fma_better', 'fma_worse', 'equal_error')
BOUNDARY_FIELDS = (
    'method', 'compiler', 'optimization', 'family', 'geopotential_boundary_m',
    'pressure_before_hex', 'pressure_after_hex', 'density_before_hex',
    'density_after_hex', 'pressure_upward', 'density_upward',
    'pressure_jump_residual_ulp', 'density_jump_residual_ulp',
)


def load_module(path: Path, alias: str):
    """Import known, checksum-verified local scientific helpers by fixed path."""
    spec = importlib.util.spec_from_file_location(alias, path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'Could not load scientific helper: {path}')
    module = importlib.util.module_from_spec(spec)
    sys.modules[alias] = module
    spec.loader.exec_module(module)
    return module


def verify_manifest(path: Path):
    """Reject modified committed science or C implementations prior to testing."""
    manifest = path / 'SHA256SUMS'
    if not manifest.is_file():
        raise RuntimeError(f'No scientific manifest: {manifest}')
    for line in manifest.read_text(encoding='utf-8').splitlines():
        if not line.strip():
            continue
        digest, relative = line.split(maxsplit=1)
        candidate = path / relative.lstrip('*')
        if not candidate.is_file() or hashlib.sha256(candidate.read_bytes()).hexdigest() != digest:
            raise RuntimeError(f'Unverified research input: {candidate}')


def serialize(fields, rows) -> str:
    """Write platform-independent UTF-8 CSV with LF terminators and fixed columns."""
    buffer = io.StringIO(newline='')
    writer = csv.DictWriter(buffer, fields, lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    return buffer.getvalue()


def main_run() -> tuple[str, str, str]:
    """Compile, execute, and compare all eight C variants without saving binaries."""
    for directory in (HERE, STRESS, V2, BOUNDARY, CONTINUITY, ORACLE, NATIVE):
        verify_manifest(directory)

    stress = load_module(STRESS / 'benchmark_stress.py', 'eb52_v3_stress_helpers')
    continuity = load_module(CONTINUITY / 'audit_continuity.py', 'eb52_v3_continuity_helpers')
    boundary = load_module(BOUNDARY / 'analyze_boundaries.py', 'eb52_v3_boundary_helpers')
    oracle = load_module(ORACLE / 'generate_oracle.py', 'eb52_v3_oracle_helpers')
    native_helpers = stress.import_v2_helpers()
    decode = native_helpers.decimal_hex_decoder()
    expected_profile = stress.native_profile()

    with (STRESS / 'stress_reference.csv').open(newline='', encoding='utf-8') as file:
        cases = list(csv.DictReader(file))
    with (STRESS / 'stress_summary.csv').open(newline='', encoding='utf-8') as file:
        old_summary = list(csv.DictReader(file))
    fixed_summary = {(r['compiler'], r['optimization'], r['family'], r['quantity']):
                     r for r in old_summary if r['strategy'] == 'boundary_bases'}
    if len(cases) != 9_300 or len(fixed_summary) != 48:
        raise RuntimeError('Historical A1 stress evidence has unexpected dimensions')
    stress_input = ''.join(f"{r['family']}\t{r['exact_hex_altitude_m']}\n" for r in cases)

    boundary_cases, pair_indices = continuity.construct_inputs(boundary)
    exact_reference = continuity.reference_values(boundary_cases, boundary, oracle)
    boundary_input = ''.join(f'{r.family}\t{r.binary_hex_m}\n' for r in boundary_cases)
    if len(boundary_cases) != 162 or len(pair_indices) != 18:
        raise RuntimeError('Historical exact boundary test inventory changed')

    summaries = []
    pairs = []
    transitions = []
    with localcontext() as ctx:
        ctx.prec = 110
        for compiler in COMPILERS:
            for optimization in OPTIMIZATIONS:
                old_errors = {}
                for method in METHODS:
                    # Use the same native compiler flags and profiling rules as
                    # the preserved stress benchmark, only replacing the C sources.
                    from shutil import which
                    import subprocess
                    if which(compiler) is None:
                        raise RuntimeError(f'Missing C23 compiler: {compiler}')
                    with TemporaryDirectory(prefix='eb52_v3_candidate_') as tmp:
                        executable = str(Path(tmp) / 'a13_eval')
                        command = [compiler, '-std=c23', '-' + optimization,
                                   '-Wall', '-Wextra', '-Wpedantic', '-Werror',
                                   '-fno-fast-math', '-ffp-contract=off',
                                   '-I', str(HERE), str(HERE / 'evaluator_driver.c'),
                                   *(str(HERE / method / f'evaluator_{family}.c')
                                     for family in FAMILIES), '-lm', '-o', executable]
                        stress.invoke_checked(command)
                        stress.invoke_checked([executable, '--selftest'])
                        profile = {}
                        for line in stress.invoke_checked([executable, '--profile']).splitlines():
                            cols = line.split(',')
                            if len(cols) != 4 or cols[0] not in FAMILIES:
                                raise RuntimeError('Malformed compiler native FP profile')
                            profile[cols[0]] = tuple(map(int, cols[1:]))
                        if profile != expected_profile:
                            raise RuntimeError(f'Unsupported native ABI: {profile!r}')
                        responses = stress.invoke_checked([executable], stress_input).splitlines()
                        boundary_responses = stress.invoke_checked([executable], boundary_input).splitlines()
                    if len(responses) != len(cases) or len(boundary_responses) != len(boundary_cases):
                        raise RuntimeError('C23 driver omitted output rows')

                    measurements = {}
                    count = defaultdict(int)
                    pair_counts = defaultdict(lambda: [0, 0, 0])
                    grid_states = defaultdict(list)
                    for position, (case, line) in enumerate(zip(cases, responses, strict=True)):
                        cols = line.split('\t')
                        if len(cols) != 5:
                            raise RuntimeError(f'Invalid C23 driver response: {line}')
                        inside = case['domain'] == 'supported'
                        if cols[0] != ('0' if inside else '3'):
                            raise RuntimeError(f'Unexpected status: {case} {line}')
                        actual = [decode(x) for x in cols[1:]]
                        if not inside:
                            if any(x != 0 for x in actual) or any(x.startswith('-') for x in cols[1:]):
                                raise RuntimeError('Failure did not zero outputs')
                            continue
                        family = case['family']
                        if case['kind'] == 'geometric_grid' and case['offset'] == '0':
                            grid_states[family].append((decode(case['exact_hex_altitude_m']),
                                                        actual[1], actual[2]))
                        bits = expected_profile[family][1]
                        for (ref_name, quantity), result, hexval in zip(FIELDS, actual, cols[1:], strict=True):
                            truth = Decimal(case[ref_name])
                            if truth <= 0 or result <= 0:
                                raise RuntimeError('Nonpositive atmospheric result')
                            error = abs(result - truth)
                            rel = error / truth
                            ulp = error / native_helpers.ulp_of(hexval, bits)
                            if rel > Decimal('0.001'):
                                raise RuntimeError('Gross discrepancy (>0.1%), not an accepted tolerance')
                            key = (family, quantity)
                            count[key] += 1
                            record = measurements.setdefault(key, {'maxrel': Decimal(0),
                                'maxulp': Decimal(0), 'worst': ('', '', '')})
                            record['maxrel'] = max(record['maxrel'], rel)
                            if ulp > record['maxulp']:
                                record['maxulp'] = ulp
                                record['worst'] = (case['case_id'], case['offset'], case['exact_hex_altitude_m'])
                            pkey = (family, quantity, position)
                            if method == 'threshold_only':
                                old_errors[pkey] = error
                            else:
                                before = old_errors[pkey]
                                if error < before:
                                    pair_counts[key][0] += 1
                                elif error > before:
                                    pair_counts[key][1] += 1
                                else:
                                    pair_counts[key][2] += 1
                    # Monotonicity over the 250 m interior grid is a structural
                    # check, not a proof for every native input. It prevents a
                    # gross or persistent physical inconsistency from hiding
                    # behind the worst-ULP summary. Adjacent boundary inputs
                    # receive a distinct, stricter audit below.
                    for family in FAMILIES:
                        grid = sorted(grid_states[family])
                        if len(grid) < 300:
                            raise RuntimeError('Incomplete 250 m grid coverage')
                        for (z0, p0, rho0), (z1, p1, rho1) in zip(grid, grid[1:]):
                            if not (z0 < z1 and p1 <= p0 and rho1 <= rho0):
                                raise RuntimeError(f'Nonmonotone physical grid in {method}/{family}')
                    for family in FAMILIES:
                        for _, quantity in FIELDS:
                            record = measurements[(family, quantity)]
                            baseline = fixed_summary[(compiler, optimization, family, quantity)]
                            summaries.append({
                                'method': method, 'compiler': compiler, 'optimization': optimization,
                                'family': family, 'quantity': quantity, 'supported_count': count[(family, quantity)],
                                'maximum_relative_error': str(record['maxrel']),
                                'maximum_error_ulp': str(record['maxulp']),
                                'previous_fixed_base_max_ulp': baseline['maximum_error_ulp'],
                                'worst_case_id': record['worst'][0],
                                'worst_offset': record['worst'][1],
                                'worst_altitude_hex': record['worst'][2],
                            })
                            if method == 'threshold_fma':
                                w, l, e = pair_counts[(family, quantity)]
                                if w + l + e != count[(family, quantity)]:
                                    raise RuntimeError('Incomplete pairwise comparison')
                                pairs.append({'compiler': compiler, 'optimization': optimization,
                                    'family': family, 'quantity': quantity, 'compared': count[(family, quantity)],
                                    'fma_better': w, 'fma_worse': l, 'equal_error': e})

                    parsed_boundary = []
                    for case, line in zip(boundary_cases, boundary_responses, strict=True):
                        cols = line.split('\t')
                        if len(cols) != 5 or cols[0] != '0':
                            raise RuntimeError(f'Invalid boundary result: {case} {line}')
                        parsed_boundary.append(cols[1:])
                    for (family, height), (before, after) in pair_indices.items():
                        old, new = parsed_boundary[before], parsed_boundary[after]
                        for k in (1, 2):
                            if decode(old[k]) <= 0 or decode(new[k]) <= 0:
                                raise RuntimeError('Nonpositive pressure or density')
                        before_true = exact_reference[before]
                        after_true = exact_reference[after]
                        for quantity, idx in [('absolute_pressure_pa', 1), ('air_density_kg_per_m3', 2)]:
                            if not (after_true[quantity] < before_true[quantity]):
                                raise RuntimeError('Unexpected nondeclining scientific boundary')
                        press_change = decode(new[1]) - decode(old[1]); density_change = decode(new[2]) - decode(old[2])
                        press_true = after_true['absolute_pressure_pa'] - before_true['absolute_pressure_pa']
                        density_true = after_true['air_density_kg_per_m3'] - before_true['air_density_kg_per_m3']
                        bits = expected_profile[family][1]
                        transitions.append({
                            'method': method, 'compiler': compiler, 'optimization': optimization,
                            'family': family, 'geopotential_boundary_m': height,
                            'pressure_before_hex': old[1], 'pressure_after_hex': new[1],
                            'density_before_hex': old[2], 'density_after_hex': new[2],
                            'pressure_upward': int(press_change > 0),
                            'density_upward': int(density_change > 0),
                            'pressure_jump_residual_ulp': str(abs(press_change-press_true) /
                                native_helpers.ulp_of(new[1], bits)),
                            'density_jump_residual_ulp': str(abs(density_change-density_true) /
                                native_helpers.ulp_of(new[2], bits)),
                        })
                    print(f'PASS: {method} {compiler} -{optimization}: '
                          f'{len(responses)} statuses, {len(boundary_responses)} boundary cases')
    return (serialize(SUMMARY_FIELDS, summaries), serialize(PAIR_FIELDS, pairs),
            serialize(BOUNDARY_FIELDS, transitions))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_mutually_exclusive_group(required=True)
    actions.add_argument('--write', action='store_true', help='Create reports exclusively')
    actions.add_argument('--verify', action='store_true', help='Compare reports against fresh rerun')
    option = parser.parse_args()
    reports = main_run()
    destinations = (HERE / 'accuracy_summary.csv', HERE / 'fma_pairwise.csv',
                    HERE / 'boundary_continuity.csv')
    if option.write and any(p.exists() for p in destinations):
        raise RuntimeError('Refusing to overwrite an existing research report')
    for path, body in zip(destinations, reports, strict=True):
        if option.write:
            with path.open('x', encoding='utf-8', newline='') as output:
                output.write(body)
        elif not path.is_file() or path.read_bytes() != body.encode('utf-8'):
            raise RuntimeError(f'Report differs from the independently reproduced run: {path.name}')
    print('PASS: 96 accuracy, 48 pairwise, 144 exact-boundary records')
    summary = list(csv.DictReader(io.StringIO(reports[0])))
    boundary = list(csv.DictReader(io.StringIO(reports[2])))
    for method in METHODS:
        for family in FAMILIES:
            worst = max(Decimal(r['maximum_error_ulp']) for r in summary
                        if r['method'] == method and r['family'] == family)
            print(f'OBSERVED: {method} {family} worst {worst:.5f} ULP')
        for quantity in ('pressure_upward', 'density_upward'):
            upward = [r for r in boundary if r['method'] == method and r[quantity] == '1']
            print(f'OBSERVED: {method} {quantity}: {len(upward)} configuration observations')
    print('NOTE: No implementation tolerance or general portability claim is accepted.')


if __name__ == '__main__':
    main()
