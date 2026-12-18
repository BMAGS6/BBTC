#!/usr/bin/env python3
"""Build independent dense geometric-altitude A1 numerical reference cases.

USSA76's historical nominal equations and source tables are implemented ONLY
by the previously verified Decimal A1 oracle. This stress package imports that
oracle without copying its equations, changing its constants, or calling a C
atmosphere evaluator. A separate C23 probe captures native binary inputs.

The dataset combines:
  * A complete 250-m geometric grid from 0 through 86,000 m;
  * A deterministic modular sequence of 256 in-domain geometric positions;
  * Every nonzero USSA76 geopotential layer transition converted to geometric;
  * All 13 source-defined 80–86 km molecular-weight knots.

For each anchor, C23 emits native offsets -4,-1,0,+1,+4 for EACH native
float/double/long-double family. The oracle evaluates at the exact binary
altitude reconstructed from %a/%La, not at the requested decimal anchor.

Outputs are reference-model values, not observations of real weather, nor
an accepted BBTC production accuracy specification. All work is offline.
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
from decimal import Decimal
from pathlib import Path
from tempfile import TemporaryDirectory

BASE = Path(__file__).resolve().parent
PARENT = BASE.parent
ORACLE_DIR = PARENT / 'EB5_2_A1_ORACLE_V1'
NATIVE_DIR = PARENT / 'EB5_2_A1_NATIVE_PRECISION_V1'
C_SOURCE = BASE / 'stress_probe.c'
OUTPUT_PATH = BASE / 'stress_reference.csv'
FAMILIES = ('float', 'double', 'long_double')
OFFSETS = (-4, -1, 0, 1, 4)
COLUMNS = (
    'case_id', 'kind', 'family', 'offset', 'exact_hex_altitude_m',
    'domain', 'layer_index', 'kinetic_temperature_k',
    'absolute_pressure_pa', 'air_density_kg_per_m3',
    'formal_speed_of_sound_m_per_s',
)


def verified_import(file: Path, module_name: str):
    """Import local version-controlled research only after hash verification.

    SHA256SUMS pins the scientific code itself; a changed oracle must undergo
    its own scientific review before being used to generate new comparisons.
    """
    manifest = file.parent / 'SHA256SUMS'
    if not manifest.is_file():
        raise RuntimeError(f'Missing scientific-source manifest: {manifest}')
    entries = [line.split(maxsplit=1) for line in manifest.read_text().splitlines()]
    hashes = {name.lstrip('*'): digest for digest, name in entries}
    if hashes.get(file.name) != hashlib.sha256(file.read_bytes()).hexdigest():
        raise RuntimeError(f'Scientific-source integrity failure: {file.name}')
    spec = importlib.util.spec_from_file_location(module_name, file)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'Cannot load {file}')
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def anchors(oracle) -> list[tuple[str, str, Decimal]]:
    """Return an intentionally reproducible, documented set of input anchors.

    The modular sequence does not invoke a pseudorandom-number generator or
    depend on its implementation, seed management, or Python version. The
    sequence's values are exact integers, which are represented by all target
    native formats. We retain coincident physical heights across categories
    because independent test categories are useful for coverage audits.
    """
    cases = []
    for z in range(0, 86_001, 250):
        cases.append((f'grid_{z:05d}', 'geometric_grid', Decimal(z)))
    for i in range(256):
        z = 1 + ((i * 12_719 + 13) % 85_999)
        cases.append((f'modular_{i:03d}', 'deterministic_interior', Decimal(z)))
    for h, _ in oracle.GEOPOTENTIAL_LAYERS[1:]:
        cases.append((f'layer_h_{int(h)}', 'geopotential_boundary',
                      oracle.geopotential_to_geometric(h)))
    for z, _ in oracle.MOLECULAR_WEIGHT_GEOMETRIC_KNOTS:
        cases.append((f'molar_z_{int(z)}', 'molecular_weight_knot', z))
    if len(cases) != 620 or len({x[0] for x in cases}) != 620:
        raise RuntimeError('Unexpected independent anchor inventory')
    if not all(Decimal(0) <= x[2] <= Decimal(86_000) for x in cases):
        raise RuntimeError('Out-of-domain stress anchor')
    return cases


def run_checked(arguments: list[str], data: str = '') -> str:
    """Execute a local compiler/probe with strict status and diagnostic capture."""
    result = subprocess.run(arguments, input=data, text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if result.returncode != 0:
        raise RuntimeError(f'{arguments!r} exited {result.returncode}\n'
                           f'stdout:\n{result.stdout}\nstderr:\n{result.stderr}')
    return result.stdout


def generate(compiler: str) -> str:
    """Compile the probe, capture all native inputs, and evaluate the Decimal oracle."""
    oracle = verified_import(ORACLE_DIR / 'generate_oracle.py', 'eb52_a13_stress_oracle')
    decoder = verified_import(NATIVE_DIR / 'run_native_precision.py',
                              'eb52_a13_stress_binary_decoder')
    if shutil.which(compiler) is None:
        raise RuntimeError(f'C23 compiler unavailable: {compiler}')
    seeds = anchors(oracle)
    payload = ''.join(f'{identifier}\t{altitude}\n'
                      for identifier, _, altitude in seeds)
    with TemporaryDirectory(prefix='eb52_stress_inputs_') as directory:
        executable = str(Path(directory) / 'stress_probe')
        run_checked([compiler, '-std=c23', '-O0', '-Wall', '-Wextra',
                     '-Wpedantic', '-Werror', '-fno-fast-math',
                     '-ffp-contract=off', str(C_SOURCE), '-lm', '-o', executable])
        raw = run_checked([executable], payload)

    captured = list(csv.DictReader(io.StringIO(raw)))
    expected_count = len(seeds) * len(FAMILIES) * len(OFFSETS)
    if len(captured) != expected_count:
        raise RuntimeError(f'Expected {expected_count} native rows, got {len(captured)}')

    case_kinds = {name: kind for name, kind, _ in seeds}
    expected_order = [(name, family, str(offset))
                      for name, _, _ in seeds for family in FAMILIES for offset in OFFSETS]
    actual_order = [(row['case_id'], row['family'], row['offset']) for row in captured]
    if actual_order != expected_order:
        raise RuntimeError('Native family/anchor/neighbor ordering or coverage changed')

    rows = []
    last_neighbors = []
    for number, row in enumerate(captured):
        altitude = decoder.exact_decimal_from_hex(row['exact_hex_altitude_m'])
        last_neighbors.append(altitude)
        if len(last_neighbors) == len(OFFSETS):
            if any(a >= b for a, b in zip(last_neighbors, last_neighbors[1:])):
                raise RuntimeError('Native nextafter neighbors were not strictly ordered')
            last_neighbors.clear()
        inside = Decimal(0) <= altitude <= Decimal(86_000)
        values = dict.fromkeys(COLUMNS, '')
        values.update({
            'case_id': row['case_id'],
            'kind': case_kinds[row['case_id']],
            'family': row['family'],
            'offset': row['offset'],
            'exact_hex_altitude_m': row['exact_hex_altitude_m'],
            'domain': 'supported' if inside else 'outside_domain',
        })
        if inside:
            ideal = oracle.evaluate_lower(altitude)
            values.update({
                'layer_index': str(ideal.layer_index),
                'kinetic_temperature_k': format(ideal.kinetic_temperature_k, '.42E'),
                'absolute_pressure_pa': format(ideal.pressure_pa, '.42E'),
                'air_density_kg_per_m3': format(ideal.density_kg_per_m3, '.42E'),
                'formal_speed_of_sound_m_per_s': format(
                    ideal.formal_speed_of_sound_m_per_s, '.42E'),
            })
        rows.append(values)

    stream = io.StringIO(newline='')
    writer = csv.DictWriter(stream, fieldnames=COLUMNS, lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    return stream.getvalue()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--write', action='store_true', help='exclusively create the native stress reference')
    mode.add_argument('--verify', action='store_true', help='regenerate and require byte-for-byte equality')
    parser.add_argument('--compiler', default='cc', help='C23 compiler for native input characterization')
    args = parser.parse_args()
    content = generate(args.compiler)
    if args.write:
        with OUTPUT_PATH.open('x', encoding='utf-8', newline='') as file:
            file.write(content)
    elif not OUTPUT_PATH.is_file() or OUTPUT_PATH.read_bytes() != content.encode('utf-8'):
        raise RuntimeError('Stress reference differs from native/scientific regeneration')
    count = len(content.splitlines()) - 1
    print(f'PASS: {count} exact binary inputs from 620 anchors across three native families')
    print('PASS: offset -4/-1/0/+1/+4 ordering and independent Decimal atmospheric physics')
    if args.verify:
        print('PASS: stress_reference.csv reproduced byte-for-byte')
    print('NOTE: Atmospheric source precision and algorithm tolerances are NOT accepted')


if __name__ == '__main__':
    main()
