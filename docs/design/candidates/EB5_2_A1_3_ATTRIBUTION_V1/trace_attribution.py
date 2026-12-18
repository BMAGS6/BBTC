#!/usr/bin/env python3
"""Trace *existing* EB5.2 A1.3 C23 algorithms without modifying tracked sources.

Scientific scope:
  - The previously verified 70-digit decimal lower-atmosphere model is the
    reference for EACH exact native hexadecimal geometric altitude.
  - Stage error is measured against that ideal reference, not against a second
    C implementation, and never interpreted as a physical-uncertainty bound.
  - Only the original V1 iterative-base and V2 immutable-base strategies are
    examined. The disfavored V2 log-ratio implementation remains preserved.

Instrumentation controls:
  1. Verify the source SHA256SUMS before reading a single evaluator file.
  2. Work exclusively in temporary build directories; never edit originals.
  3. Insert one stderr-only trace *after* the completed result has been stored.
  4. Run baseline and instrumented binaries under identical compiler flags.
  5. Require byte-identical stdout; instrumentation must not perturb outputs.
  6. Decode full-precision %a / %La using the earlier verified native decoder.

A trace identifies the error present at a numerical stage, not a causal error
budget. Operation-by-operation attribution and accepted tolerances are future
steps. Native ABI, compiler, libm and FP environment can change the results.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import importlib.util
import io
import shutil
import subprocess
import sys
from collections import defaultdict
from decimal import Decimal, localcontext
from pathlib import Path
from tempfile import TemporaryDirectory

BASE = Path(__file__).resolve().parent
ROOT = BASE.parent
V1 = ROOT / 'EB5_2_A1_3_NATIVE_EVALUATOR_V1'
V2 = ROOT / 'EB5_2_A1_3_NATIVE_EVALUATOR_V2'
ORACLE = ROOT / 'EB5_2_A1_ORACLE_V1'
NATIVE = ROOT / 'EB5_2_A1_NATIVE_PRECISION_V1'
STRESS = ROOT / 'EB5_2_A1_3_STRESS_V1'
OUT = BASE / 'attribution_summary.csv'
MISMATCH = BASE / 'layer_selection.csv'
FAMILIES = ('float', 'double', 'long_double')
STRATEGIES = ('v1', 'boundary_bases')
FIELDS = ('geopotential_altitude_m', 'base_temperature_k', 'base_pressure_pa',
          'molecular_temperature_k', 'weight_ratio', 'pressure_pa', 'density_kg_per_m3')
COLUMNS = ('strategy', 'compiler', 'optimization', 'family', 'stage', 'samples',
           'maximum_relative_error', 'maximum_ulp_error', 'worst_case', 'worst_offset',
           'worst_hex_altitude', 'traced_output_matches_baseline')
LAYER_COLUMNS = ('strategy', 'compiler', 'optimization', 'family', 'cases_tested',
                 'layer_mismatches', 'first_mismatch_case', 'first_mismatch_hex')


def require_sha(directory: Path) -> None:
    """Treat the checkpoint's manifest as the precise experiment input identity."""
    manifest = directory / 'SHA256SUMS'
    if not manifest.is_file():
        raise RuntimeError(f'Missing committed source manifest: {directory}')
    lines = manifest.read_text(encoding='utf-8').splitlines()
    if not lines:
        raise RuntimeError('Empty source checksum manifest')
    for line in lines:
        digest, name = line.split(maxsplit=1)
        path = directory / name.lstrip('*')
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise RuntimeError(f'Modified earlier experiment: {path}')


def module_at(name: str, path: Path):
    """Import existing scientific helpers without altering their source files."""
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'Could not import verified reference helper: {path}')
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def check_cmd(arguments: list[str], *, data: str | None = None) -> subprocess.CompletedProcess:
    """Capture both output channels, rejecting failures with complete diagnostics."""
    result = subprocess.run(arguments, input=data, capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(f'Command failed: {arguments}\n{result.stdout}\n{result.stderr}')
    return result


def cases_to_trace() -> list[dict[str, str]]:
    """Use a deterministic, non-tuned subset with dense boundary-neighbor coverage.

    Keep every native center point from the complete 620-anchor stress dataset.
    Additionally retain all four nonzero offsets at geopotential boundaries,
    all Table-8 molecular-weight knots, and the troublesome modular_169 point.
    Exclude unsupported inputs from the stage analysis, while original status
    behavior remains covered by the upstream 9300-vector experiment.
    """
    with (STRESS / 'stress_reference.csv').open(newline='', encoding='utf-8') as f:
        all_cases = list(csv.DictReader(f))
    if len(all_cases) != 9_300:
        raise RuntimeError('Unexpected or truncated upstream stress dataset')
    out = [r for r in all_cases if r['domain'] == 'supported' and
           (r['offset'] == '0' or r['kind'] in
            ('geopotential_boundary', 'molecular_weight_knot') or
            r['case_id'] == 'modular_169')]
    if len(out) < 1_860 or len(set((r['case_id'], r['family'], r['offset']) for r in out)) != len(out):
        raise RuntimeError('Missing native centers or duplicate stress keys')
    return out


def source_path(strategy: str, family: str) -> Path:
    if strategy == 'v1':
        return V1 / f'evaluator_{family}.c'
    if strategy == 'boundary_bases':
        return V2 / 'boundary_bases' / f'evaluator_{family}.c'
    raise RuntimeError('Unknown experiment')


def instrument_source(original: str, family: str) -> str:
    """Append trace AFTER the algorithm's final store; don't change equations.

    A strictly unique textual insertion point makes changes to the verified
    upstream source fail closed rather than silently instrumenting a wrong path.
    For float, C varargs promotion to double preserves its exact binary value.
    For long double, use %La, never cast to double.
    """
    insertion = '    *out_sample = result;\n'
    if original.count(insertion) != 1:
        raise RuntimeError(f'Missing or ambiguous post-result insertion point: {family}')
    if original.count('#include "evaluator.h"') != 1:
        raise RuntimeError('Unexpected include inventory')
    fmt = '%La' if family == 'long_double' else '%a'
    vals = ['geopotential_altitude_m', 'base_temperature_k', 'base_pressure_pa',
            'molecular_temperature_k', 'weight_ratio', 'pressure_pa', 'density_kg_per_m3']
    if family == 'float':
        args = ',\n        '.join(f'(double){x}' for x in vals)
    else:
        args = ',\n        '.join(vals)
    trace = (f'    /* OBSERVATIONAL TRACE ONLY: all arithmetic and output stores already complete. */\n'
             f'    fprintf(stderr, "TRACE\\t{family}\\t%zu\\t' + '\\t'.join([fmt] * len(vals)) +
             f'\\n", selected_layer,\n        {args});\n')
    return original.replace('#include "evaluator.h"', '#include "evaluator.h"\n#include <stdio.h>', 1).replace(
        insertion, insertion + trace, 1)


def c_sources(strategy: str, directory: Path, traced: bool) -> list[str]:
    """Copy original evaluator sources into a throwaway, isolated build tree."""
    src = V1 if strategy == 'v1' else V2
    result = []
    for family in FAMILIES:
        original = source_path(strategy, family).read_text(encoding='utf-8')
        output = directory / f'evaluator_{family}.c'
        output.write_text(instrument_source(original, family) if traced else original,
                          encoding='utf-8')
        result.append(str(output))
    shutil.copy2(src / 'evaluator_driver.c', directory / 'evaluator_driver.c')
    shutil.copy2(src / 'evaluator.h', directory / 'evaluator.h')
    return [str(directory / 'evaluator_driver.c'), *result]


def build_run(strategy: str, compiler: str, opt: str, traced: bool,
              requests: str, profile: dict[str, tuple[int, int, int]]) -> subprocess.CompletedProcess:
    """Build and run verified sources with or without minimally invasive trace."""
    with TemporaryDirectory(prefix='eb52_attribution_') as temp:
        directory = Path(temp)
        sources = c_sources(strategy, directory, traced)
        binary = str(directory / 'evaluator')
        check_cmd([compiler, '-std=c23', f'-{opt}', '-Wall', '-Wextra', '-Wpedantic',
                   '-Werror', '-fno-fast-math', '-ffp-contract=off', '-I', str(directory),
                   *sources, '-lm', '-o', binary])
        check_cmd([binary, '--selftest'])
        raw_profile = check_cmd([binary, '--profile']).stdout.splitlines()
        got = {}
        for line in raw_profile:
            parts = line.split(',')
            if len(parts) != 4:
                raise RuntimeError('Unexpected native profile')
            got[parts[0]] = tuple(int(x) for x in parts[1:])
        if got != profile:
            raise RuntimeError(f'Native ABI changed: {compiler} {opt}')
        return check_cmd([binary], data=requests)


def csv_string(columns: tuple[str, ...], rows: list[dict]) -> str:
    buf = io.StringIO(newline='')
    writer = csv.DictWriter(buf, fieldnames=columns, lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    return buf.getvalue()


def main_work() -> tuple[str, str, int]:
    """Validate exact output identity and compare stage values to Decimal truth."""
    for directory in (V1, V2, STRESS):
        require_sha(directory)
    for compiler in ('gcc', 'clang'):
        if shutil.which(compiler) is None:
            raise RuntimeError(f'Missing C23 compiler: {compiler}')
    with (NATIVE / 'precision_profile.csv').open(newline='', encoding='utf-8') as f:
        profile_rows = list(csv.DictReader(f))
    profile = {r['family']: (int(r['radix']), int(r['mantissa_digits']),
                             int(r['storage_bytes'])) for r in profile_rows}
    if set(profile) != set(FAMILIES):
        raise RuntimeError('Unexpected native-family profile')
    oracle = module_at('eb52_attribution_oracle', ORACLE / 'generate_oracle.py')
    v2 = module_at('eb52_attribution_ulp', V2 / 'run_evaluation.py')
    decoder = v2.decimal_hex_decoder()
    cases = cases_to_trace()
    requests = ''.join(f"{r['family']}\t{r['exact_hex_altitude_m']}\n" for r in cases)
    stage_rows = []
    layer_rows = []
    with localcontext() as ctx:
        ctx.prec = 95
        # Calculate the ideal state for the exact binary input ONCE; same truth
        # is shared across compilers and strategies to avoid circular testing.
        expected = []
        bases = oracle._layer_bases()
        for case in cases:
            z = decoder(case['exact_hex_altitude_m'])
            state = oracle.evaluate_lower(z)
            expected.append({
                'geopotential_altitude_m': state.geopotential_altitude_m,
                'base_temperature_k': bases[state.layer_index][1],
                'base_pressure_pa': bases[state.layer_index][2],
                'molecular_temperature_k': state.molecular_temperature_k,
                'weight_ratio': state.molecular_weight_ratio,
                'pressure_pa': state.pressure_pa,
                'density_kg_per_m3': state.density_kg_per_m3,
                'layer_index': state.layer_index,
            })
        for strategy in STRATEGIES:
            for compiler in ('gcc', 'clang'):
                for opt in ('O0', 'O2'):
                    plain = build_run(strategy, compiler, opt, False, requests, profile)
                    traced = build_run(strategy, compiler, opt, True, requests, profile)
                    if traced.stdout != plain.stdout:
                        raise RuntimeError(f'INSTRUMENTATION CHANGED RESULTS: {strategy} {compiler} {opt}')
                    outputs = plain.stdout.splitlines()
                    if len(outputs) != len(cases):
                        raise RuntimeError('Original evaluator did not emit all requests')
                    traces = traced.stderr.splitlines()
                    if len(traces) != len(cases):
                        raise RuntimeError(f'Unexpected traced count {strategy} {compiler} {opt}: {len(traces)}')
                    stats = defaultdict(lambda: {'count': 0, 'max_ulp': Decimal(-1),
                                                 'max_rel': Decimal(0), 'worst': None})
                    layers = defaultdict(lambda: {'count': 0, 'bad': 0, 'first': None})
                    for case, ideal, out_line, tline in zip(cases, expected, outputs, traces, strict=True):
                        if len(out_line.split('\t')) != 5 or out_line.split('\t')[0] != '0':
                            raise RuntimeError('Unexpected native status/output')
                        parts = tline.split('\t')
                        if len(parts) != 10 or parts[0] != 'TRACE' or parts[1] != case['family']:
                            raise RuntimeError('Corrupt or reordered trace stream')
                        family = case['family']
                        key = family
                        layer = layers[key]
                        layer['count'] += 1
                        layer_mismatch = int(parts[2]) != ideal['layer_index']
                        if layer_mismatch:
                            layer['bad'] += 1
                            if layer['first'] is None:
                                layer['first'] = case
                        for stage, value_hex in zip(FIELDS, parts[3:], strict=True):
                            # Comparing base states from DIFFERENT layers makes
                            # an ordinary boundary-selection disagreement look
                            # like astronomical arithmetic error. Record these
                            # cases in the separate layer-selection report and
                            # exclude them ONLY from base-state summaries.
                            if layer_mismatch and stage in ('base_temperature_k', 'base_pressure_pa'):
                                continue
                            native = decoder(value_hex)
                            truth = ideal[stage]
                            abs_error = abs(native - truth)
                            rel = abs_error / abs(truth) if truth else Decimal(0)
                            # ULP is undefined for zero and may be unhelpful at
                            # underflow; zero-specific observations use rel=0.
                            ulp = (abs_error / v2.ulp_of(value_hex, profile[family][1])
                                   if native > 0 and truth > 0 else Decimal(0))
                            item = stats[(family, stage)]
                            item['count'] += 1
                            if rel > item['max_rel']:
                                item['max_rel'] = rel
                            if ulp > item['max_ulp']:
                                item['max_ulp'] = ulp
                                item['worst'] = case
                    for family in FAMILIES:
                        layer = layers[family]
                        first = layer['first']
                        layer_rows.append(dict(strategy=strategy, compiler=compiler,
                                               optimization=opt, family=family,
                                               cases_tested=layer['count'],
                                               layer_mismatches=layer['bad'],
                                               first_mismatch_case=first['case_id'] if first else '',
                                               first_mismatch_hex=first['exact_hex_altitude_m'] if first else ''))
                        for stage in FIELDS:
                            s = stats[(family, stage)]
                            expected_count = (layer['count'] - layer['bad']
                                              if stage in ('base_temperature_k', 'base_pressure_pa')
                                              else layer['count'])
                            if s['count'] != expected_count or s['worst'] is None:
                                raise RuntimeError('Incomplete stage measurement')
                            worst = s['worst']
                            stage_rows.append(dict(
                                strategy=strategy, compiler=compiler, optimization=opt,
                                family=family, stage=stage, samples=s['count'],
                                maximum_relative_error=format(s['max_rel'], '.12E'),
                                maximum_ulp_error=format(s['max_ulp'], '.12E'),
                                worst_case=worst['case_id'], worst_offset=worst['offset'],
                                worst_hex_altitude=worst['exact_hex_altitude_m'],
                                traced_output_matches_baseline='yes'))
                    print(f'PASS: {strategy} {compiler} -{opt}: '
                          f'{len(cases)} stage traces; exact baseline output preserved')
    return csv_string(COLUMNS, stage_rows), csv_string(LAYER_COLUMNS, layer_rows), len(cases)


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--write', action='store_true', help='create both reports exclusively')
    mode.add_argument('--verify', action='store_true', help='require byte-identical regeneration')
    args = p.parse_args()
    a, b, n = main_work()
    if args.write:
        # Avoid partial evidence mutation: require both outputs absent first.
        if OUT.exists() or MISMATCH.exists():
            raise RuntimeError('Reports already exist; use --verify, not --write')
        OUT.write_text(a, encoding='utf-8', newline='')
        MISMATCH.write_text(b, encoding='utf-8', newline='')
    elif not OUT.is_file() or not MISMATCH.is_file() or (
            OUT.read_bytes() != a.encode('utf-8') or MISMATCH.read_bytes() != b.encode('utf-8')):
        raise RuntimeError('Attribution report does not reproduce byte-for-byte')
    print(f'PASS: {n} supported exact native inputs per build; 8 build configurations')
    print('PASS: 168 per-stage summaries; 24 native layer-selection summaries')
    print('NOTE: Stage errors are diagnostic correlations, NOT causal error bounds')
    if args.verify:
        print('PASS: both attribution reports reproduced byte-for-byte')


if __name__ == '__main__':
    main()
