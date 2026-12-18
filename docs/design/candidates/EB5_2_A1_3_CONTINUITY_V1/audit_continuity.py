#!/usr/bin/env python3
"""Audit experimental C23 atmospheric outputs at exact native layer boundaries.

Scientific and numerical purpose
--------------------------------
The U.S. Standard Atmosphere 1976 lower-atmosphere model uses *geopotential*
layer bases, whereas our experimental APIs receive *geometric* altitudes.
Existing EB5.2 boundary evidence defines an exact-input transition for each
native floating-point family. This tool tests the numerical values immediately
on either side of those exact transitions.

For each of the six nonzero internal layer boundaries, each of the three native
float families, and each of three preserved algorithms (V1, V2 log-ratio,
V2 fixed-base), evaluate:

  1. Seven nearby exact binary inputs from the previously verified boundary
     audit. This tests pointwise error around a transition.
  2. The immediate predecessor of the first representable native input
     mathematically on/above the boundary, plus that first input. This
     isolates one exact transition in native input space.

The authoritative expected value at each exact binary input is calculated by
our previously verified independent Decimal scientific oracle. No C evaluator
is used to derive truth; the C output is compared *against* that truth.

The diagnostic 'jump residual' for an output q is

    (C(q_after) - C(q_before)) - (oracle(q_after) - oracle(q_before)).

An exactly continuous mathematical function may legitimately change between
adjacent *different* native altitudes. Comparing raw output differences with
zero would therefore be incorrect. The jump residual removes this ordinary
physical change and reports additional numerical mismatch in ULP of the
right-hand C output. The residual is a diagnostic, NOT an accepted bound.

All source-code dependencies are checked against their own SHA256SUMS files.
No production source or research baseline is edited, no network is accessed,
and all C executables are built in temporary directories.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import importlib.util
import io
import sys
from collections import defaultdict
from dataclasses import dataclass
from decimal import Decimal, localcontext
from fractions import Fraction
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
BOUNDARY = ROOT / 'EB5_2_A1_3_BOUNDARY_RULE_V1'
ORACLE = ROOT / 'EB5_2_A1_ORACLE_V1'
STRESS = ROOT / 'EB5_2_A1_3_STRESS_V1'
V1 = ROOT / 'EB5_2_A1_3_NATIVE_EVALUATOR_V1'
V2 = ROOT / 'EB5_2_A1_3_NATIVE_EVALUATOR_V2'
FAMILIES = ('float', 'double', 'long_double')
STRATEGIES = ('v1', 'log_ratio', 'boundary_bases')
COMPILERS = ('gcc', 'clang')
OPTIMIZATIONS = ('O0', 'O2')
FIELDS = (
    ('kinetic_temperature_k', 'temperature_k'),
    ('absolute_pressure_pa', 'absolute_pressure_pa'),
    ('air_density_kg_per_m3', 'air_density_kg_per_m3'),
    ('formal_speed_of_sound_m_per_s', 'speed_of_sound_m_per_s'),
)
COLUMNS = (
    'strategy', 'compiler', 'optimization', 'family', 'geopotential_boundary_m',
    'quantity', 'nearby_case_count', 'max_pointwise_error_ulp',
    'max_pointwise_relative_error', 'transition_jump_residual_ulp',
    'transition_jump_residual_relative_to_boundary_value',
    'pressure_or_density_increased_at_transition',
)


@dataclass(frozen=True)
class Case:
    """One exact native altitude and the boundary it was chosen to test."""
    family: str
    boundary_m: int
    role: str
    binary_hex_m: str


def read_csv(path: Path) -> list[dict[str, str]]:
    """Read a fully materialized research CSV; never demote native values."""
    with path.open(encoding='utf-8', newline='') as file:
        return list(csv.DictReader(file))


def verify_manifest(directory: Path) -> None:
    """Ensure imported scientific and C source files still match reviewed bytes."""
    manifest = directory / 'SHA256SUMS'
    if not manifest.is_file():
        raise RuntimeError(f'Missing source integrity manifest: {manifest}')
    for entry in manifest.read_text(encoding='utf-8').splitlines():
        if not entry.strip():
            continue
        digest, filename = entry.split(maxsplit=1)
        target = directory / filename.lstrip('*')
        if not target.is_file() or hashlib.sha256(target.read_bytes()).hexdigest() != digest:
            raise RuntimeError(f'Modified reviewed research source: {target}')


def load_module(path: Path, alias: str):
    """Import a reviewed local helper, with distinct names for each audit."""
    spec = importlib.util.spec_from_file_location(alias, path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'Cannot import local research module {path}')
    module = importlib.util.module_from_spec(spec)
    sys.modules[alias] = module
    spec.loader.exec_module(module)
    return module


def construct_inputs(boundary_module) -> tuple[list[Case], dict[tuple[str, int], tuple[int, int]]]:
    """Use all 126 old cases plus 36 exact predecessor/threshold inputs.

    The exact transition pair is indispensable: a seven-point neighborhood
    around a *rounded* mathematical boundary is not guaranteed to contain
    the actual first native value belonging to the new layer.
    """
    cases = []
    for row in read_csv(BOUNDARY / 'boundary_cases.csv'):
        cases.append(Case(row['family'], int(row['geopotential_boundary_m']),
                          'neighborhood', row['exact_hex_geometric_m']))
    if len(cases) != 126:
        raise RuntimeError('Unexpected historical boundary neighborhood inventory')

    pairs = {}
    for row in read_csv(BOUNDARY / 'boundary_thresholds.csv'):
        family = row['family']
        boundary_m = int(row['geopotential_boundary_m'])
        left = row['immediate_predecessor_hex']
        right = row['first_native_geometric_hex_on_or_above']
        key = (family, boundary_m)
        if key in pairs:
            raise RuntimeError('Duplicate family/boundary threshold')
        exact_z = Fraction(boundary_module.R * boundary_m,
                           boundary_module.R - boundary_m)
        if not (boundary_module.decode_hex(left) < exact_z <=
                boundary_module.decode_hex(right)):
            raise RuntimeError('Native threshold proof failed')
        pairs[key] = (len(cases), len(cases) + 1)
        cases.append(Case(family, boundary_m, 'before', left))
        cases.append(Case(family, boundary_m, 'after', right))

    if len(cases) != 162 or len(pairs) != 18:
        raise RuntimeError('Expected exactly 162 tested cases and 18 transition pairs')
    return cases, pairs


def reference_values(cases, boundary_module, oracle_module):
    """Evaluate source equations at an exact reconstructed binary input.

    Fraction reconstructs a complete hex significand, including all 64 bits
    of x86 extended precision. Decimal division occurs only with a generous
    precision context. The oracle's historical scientific precision and
    experimental piecewise-linear molar-weight interpolation are unchanged.
    """
    results = []
    with localcontext() as ctx:
        ctx.prec = 110
        for case in cases:
            ratio = boundary_module.decode_hex(case.binary_hex_m)
            altitude = Decimal(ratio.numerator) / Decimal(ratio.denominator)
            if altitude < 0 or altitude > 86_000:
                raise RuntimeError('Unexpected out-of-domain internal boundary altitude')
            ideal = oracle_module.evaluate_lower(altitude)
            if ideal.layer_index != boundary_module.exact_layer(ratio):
                raise RuntimeError('Scientific oracle layer disagrees with rational boundary')
            results.append({
                'temperature_k': ideal.kinetic_temperature_k,
                'absolute_pressure_pa': ideal.pressure_pa,
                'air_density_kg_per_m3': ideal.density_kg_per_m3,
                'speed_of_sound_m_per_s': ideal.formal_speed_of_sound_m_per_s,
            })
    return results


def audit() -> str:
    """Build all twelve original C variants and summarize continuity residuals."""
    for source in (BOUNDARY, ORACLE, STRESS, V1, V2):
        verify_manifest(source)
    boundary = load_module(BOUNDARY / 'analyze_boundaries.py', 'eb52_continuity_boundaries')
    oracle = load_module(ORACLE / 'generate_oracle.py', 'eb52_continuity_oracle')
    stress = load_module(STRESS / 'benchmark_stress.py', 'eb52_continuity_stress')
    helpers = stress.import_v2_helpers()
    decode = helpers.decimal_hex_decoder()
    profiles = stress.native_profile()
    cases, transition_pairs = construct_inputs(boundary)
    ideal = reference_values(cases, boundary, oracle)
    requests = ''.join(f'{case.family}\t{case.binary_hex_m}\n' for case in cases)
    rows = []

    with localcontext() as ctx:
        ctx.prec = 110
        for compiler in COMPILERS:
            for opt in OPTIMIZATIONS:
                for strategy in STRATEGIES:
                    output_lines = stress.compile_and_run(
                        strategy, compiler, opt, requests, profiles)
                    if len(output_lines) != len(cases):
                        raise RuntimeError('Truncated C23 protocol output')
                    observed = []
                    for case, line in zip(cases, output_lines, strict=True):
                        cols = line.split('\t')
                        if len(cols) != 5 or cols[0] != '0':
                            raise RuntimeError(f'C evaluator rejected valid boundary: {case}')
                        values = {field: (decode(hexval), hexval)
                                  for (_, field), hexval in zip(FIELDS, cols[1:], strict=True)}
                        if any(v <= 0 for v, _ in values.values()):
                            raise RuntimeError('Nonpositive C atmospheric output')
                        observed.append(values)

                    for family in FAMILIES:
                        for height in (11_000, 20_000, 32_000, 47_000, 51_000, 71_000):
                            neighbors = [i for i, c in enumerate(cases)
                                         if c.family == family and c.boundary_m == height
                                         and c.role == 'neighborhood']
                            if len(neighbors) != 7:
                                raise RuntimeError('Lost one or more verified neighbor cases')
                            before_index, after_index = transition_pairs[(family, height)]
                            for _, quantity in FIELDS:
                                bits = profiles[family][1]
                                largest_ulp = Decimal(0)
                                largest_rel = Decimal(0)
                                for i in neighbors + [before_index, after_index]:
                                    c_val, c_hex = observed[i][quantity]
                                    exact = ideal[i][quantity]
                                    err = abs(c_val - exact)
                                    largest_ulp = max(largest_ulp, err / helpers.ulp_of(c_hex, bits))
                                    largest_rel = max(largest_rel, err / exact)
                                c_before = observed[before_index][quantity][0]
                                c_after, c_hex = observed[after_index][quantity]
                                r_before = ideal[before_index][quantity]
                                r_after = ideal[after_index][quantity]
                                residual = (c_after - c_before) - (r_after - r_before)
                                residual_ulp = abs(residual) / helpers.ulp_of(c_hex, bits)
                                residual_rel = abs(residual) / r_after
                                increased = int(quantity in ('absolute_pressure_pa',
                                                             'air_density_kg_per_m3')
                                                and c_after > c_before)
                                rows.append({
                                    'strategy': strategy,
                                    'compiler': compiler,
                                    'optimization': opt,
                                    'family': family,
                                    'geopotential_boundary_m': height,
                                    'quantity': quantity,
                                    'nearby_case_count': 9,
                                    'max_pointwise_error_ulp': f'{largest_ulp:.12E}',
                                    'max_pointwise_relative_error': f'{largest_rel:.12E}',
                                    'transition_jump_residual_ulp': f'{residual_ulp:.12E}',
                                    'transition_jump_residual_relative_to_boundary_value': f'{residual_rel:.12E}',
                                    'pressure_or_density_increased_at_transition': increased,
                                })
                    print(f'PASS: {strategy} {compiler} -{opt}: '
                          f'{len(cases)} valid boundary inputs; '
                          f'{len(transition_pairs)} exact transitions', flush=True)

    if len(rows) != 864:
        raise RuntimeError(f'Expected 864 continuity summary rows; got {len(rows)}')
    out = io.StringIO(newline='')
    writer = csv.DictWriter(out, fieldnames=COLUMNS, lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    return out.getvalue()


def main() -> None:
    """Provide explicit non-overwriting generation and byte-exact verification."""
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_mutually_exclusive_group(required=True)
    actions.add_argument('--write', action='store_true', help='create evidence file exclusively')
    actions.add_argument('--verify', action='store_true', help='recalculate and compare exact bytes')
    options = parser.parse_args()
    result = audit()
    output = HERE / 'continuity_summary.csv'
    if options.write:
        with output.open('x', encoding='utf-8', newline='') as file:
            file.write(result)
    elif not output.is_file() or output.read_bytes() != result.encode('utf-8'):
        raise RuntimeError('Continuity summary does not match independent rerun')
    print('PASS: 864 per-strategy/compiler/precision/boundary/output summaries')
    print('NOTE: observed continuity residuals are NOT accepted numerical tolerances')
    if options.verify:
        print('PASS: continuity_summary.csv reproduced byte-for-byte')


if __name__ == '__main__':
    main()
