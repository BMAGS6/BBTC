#!/usr/bin/env python3
"""Independent USSA76 lower-atmosphere arithmetic reference generator.

This script does NOT import BBTC/CoH, use binary floating point for equations,
fetch remote resources, or claim to implement USSA76 above 86 km.

Scientific source: U.S. Standard Atmosphere, 1976, NASA-TM-X-74335,
NOAA-S/T-76-1562, Part 1 Tables 2/4/8 and Eqs. 18, 19, 22, 33a/b,
42, 50. Source constants are *historical USSA76 constants*.

The 80-86 km molecular-weight knots are source Table 8 (right/geometric side).
Linear interpolation between those geometric knots is a *BBTC proposed numerical
convention*, not asserted to be a unique method specified by the source.

Outputs are calculated, not independent measured observations, and their many
printed digits indicate arithmetic precision, NOT model physical accuracy.
"""

from __future__ import annotations

import argparse
import csv
from decimal import Decimal, localcontext
from pathlib import Path
from typing import NamedTuple

# Prevent changing this without a deliberate independent source review.
PRECISION = 70
D = Decimal
RADIUS_M = D('6356766')
G0_M_PER_S2 = D('9.80665')
R_STAR_J_PER_KMOL_K = D('8314.32')
M0_KG_PER_KMOL = D('28.9644')
P0_PA = D('101325')
T0_K = D('288.15')
GAMMA = D('1.40')
MAX_GEOMETRIC_ALTITUDE_M = D('86000')

# (base geopotential H, lapse in K/km, divide by 1000 for K/m).
# Seven layers and their *seven* lapse gradients (USSA76 Table 4).
GEOPOTENTIAL_LAYERS = (
    (D('0'), D('-6.5')),
    (D('11000'), D('0')),
    (D('20000'), D('1.0')),
    (D('32000'), D('2.8')),
    (D('47000'), D('0')),
    (D('51000'), D('-2.8')),
    (D('71000'), D('-2.0')),
)

# USSA76 Table 8's *geometric* Z and M/M0 columns.  Source has 13 knots.
# Do not silently substitute a geopotential column or independently smooth.
MOLECULAR_WEIGHT_GEOMETRIC_KNOTS = (
    (D('80000'), D('1.000000')),
    (D('80500'), D('0.999996')),
    (D('81000'), D('0.999989')),
    (D('81500'), D('0.999971')),
    (D('82000'), D('0.999941')),
    (D('82500'), D('0.999909')),
    (D('83000'), D('0.999870')),
    (D('83500'), D('0.999829')),
    (D('84000'), D('0.999786')),
    (D('84500'), D('0.999741')),
    (D('85000'), D('0.999694')),
    (D('85500'), D('0.999641')),
    (D('86000'), D('0.999579')),
)

CSV_HEADER = (
    'case_id', 'geometric_altitude_m', 'geopotential_altitude_m',
    'molecular_temperature_k', 'molecular_weight_ratio_m_over_m0',
    'kinetic_temperature_k', 'absolute_pressure_pa',
    'air_density_kg_per_m3', 'formal_speed_of_sound_m_per_s',
    'layer_index', 'case_kind', 'source_basis',
)


class AtmosphereState(NamedTuple):
    geometric_altitude_m: Decimal
    geopotential_altitude_m: Decimal
    molecular_temperature_k: Decimal
    molecular_weight_ratio: Decimal
    kinetic_temperature_k: Decimal
    pressure_pa: Decimal
    density_kg_per_m3: Decimal
    formal_speed_of_sound_m_per_s: Decimal
    layer_index: int


def geometric_to_geopotential(z_m: Decimal) -> Decimal:
    """USSA76 Eq. 18; z and output both in metres."""
    with localcontext() as ctx:
        ctx.prec = PRECISION
        return RADIUS_M * z_m / (RADIUS_M + z_m)


def geopotential_to_geometric(h_m: Decimal) -> Decimal:
    """USSA76 Eq. 19; h and output both in metres."""
    with localcontext() as ctx:
        ctx.prec = PRECISION
        return RADIUS_M * h_m / (RADIUS_M - h_m)


def molecular_weight_ratio(z_m: Decimal) -> Decimal:
    """Table 8 plus proposed piecewise-linear *geometric* interpolation.

    Only valid on the lower model's closed geometric interval [0, 86000] m.
    At and below 80000 m, the standard's mean molecular weight is M0.
    """
    if z_m < D('0') or z_m > MAX_GEOMETRIC_ALTITUDE_M:
        raise ValueError('unsupported geometric altitude')
    if z_m <= D('80000'):
        return D('1')
    for index in range(1, len(MOLECULAR_WEIGHT_GEOMETRIC_KNOTS)):
        low_z, low_ratio = MOLECULAR_WEIGHT_GEOMETRIC_KNOTS[index - 1]
        high_z, high_ratio = MOLECULAR_WEIGHT_GEOMETRIC_KNOTS[index]
        if z_m <= high_z:
            return low_ratio + (high_ratio - low_ratio) * ((z_m - low_z) / (high_z - low_z))
    raise AssertionError('Table 8 coverage gap')


def _layer_bases() -> tuple[tuple[Decimal, Decimal, Decimal], ...]:
    """Recursively integrate each lower-layer pressure base from USSA76."""
    out = [(D('0'), T0_K, P0_PA)]
    for i in range(len(GEOPOTENTIAL_LAYERS) - 1):
        h0, lapse_k_per_km = GEOPOTENTIAL_LAYERS[i]
        h1, _ = GEOPOTENTIAL_LAYERS[i + 1]
        _, t0, p0 = out[i]
        t1 = t0 + (lapse_k_per_km / D('1000')) * (h1 - h0)
        if lapse_k_per_km == 0:
            exponent = -G0_M_PER_S2 * M0_KG_PER_KMOL * (h1 - h0) / (R_STAR_J_PER_KMOL_K * t0)
            p1 = p0 * exponent.exp()
        else:
            lapse_k_per_m = lapse_k_per_km / D('1000')
            exponent = G0_M_PER_S2 * M0_KG_PER_KMOL / (R_STAR_J_PER_KMOL_K * lapse_k_per_m)
            p1 = p0 * (exponent * (t0 / t1).ln()).exp()
        out.append((h1, t1, p1))
    return tuple(out)


def evaluate_lower(z_m: Decimal) -> AtmosphereState:
    """Evaluate dry USSA76 lower model, 0–86000 m inclusive.

    Separates molecular-scale Tm, kinetic T, and density/sound relations.
    Upper-limit acoustic output is a *formal coefficient*, not proof of fluid
    acoustics at that altitude or validity for a physical projectile.
    """
    if not z_m.is_finite() or not (D('0') <= z_m <= MAX_GEOMETRIC_ALTITUDE_M):
        raise ValueError('altitude must be finite and within [0, 86000] m')
    with localcontext() as ctx:
        ctx.prec = PRECISION
        h_m = geometric_to_geopotential(z_m)
        bases = _layer_bases()
        layer_index = 0
        for i, (layer_h_m, _) in enumerate(GEOPOTENTIAL_LAYERS):
            if h_m >= layer_h_m:
                layer_index = i
            else:
                break
        h_base, t_base, p_base = bases[layer_index]
        gradient_k_per_m = GEOPOTENTIAL_LAYERS[layer_index][1] / D('1000')
        t_m = t_base + gradient_k_per_m * (h_m - h_base)
        if gradient_k_per_m == 0:
            exponent = -G0_M_PER_S2 * M0_KG_PER_KMOL * (h_m - h_base) / (R_STAR_J_PER_KMOL_K * t_base)
            p = p_base * exponent.exp()
        else:
            exponent = G0_M_PER_S2 * M0_KG_PER_KMOL / (R_STAR_J_PER_KMOL_K * gradient_k_per_m)
            p = p_base * (exponent * (t_base / t_m).ln()).exp()
        weight_ratio = molecular_weight_ratio(z_m)
        t_k = t_m * weight_ratio
        rho = p * M0_KG_PER_KMOL / (R_STAR_J_PER_KMOL_K * t_m)
        a = (GAMMA * R_STAR_J_PER_KMOL_K * t_m / M0_KG_PER_KMOL).sqrt()
        return AtmosphereState(z_m, h_m, t_m, weight_ratio, t_k, p, rho, a, layer_index)


def _precision_string(value: Decimal) -> str:
    """Preserve 26 significant digits: more than standard data justify, for QA."""
    return '0' if value.is_zero() else format(value, '.25E')


def create_cases() -> tuple[tuple[str, Decimal, str, str], ...]:
    """Return ordered, unique cases without binary-float conversions.

    Micro-metre bracketing is arithmetic continuity evidence, NOT C nextafter
    testing. Native nextafter vectors must be generated for each C family.
    """
    cases: dict[str, tuple[str, Decimal, str, str]] = {}

    def add(case_id: str, z_m: Decimal, kind: str, basis: str) -> None:
        assert case_id not in cases, case_id
        assert D('0') <= z_m <= D('86000'), case_id
        cases[case_id] = (case_id, z_m, kind, basis)

    add('sea_level', D('0'), 'anchor', 'USSA76 Table 2')
    for m in (1000, 5000, 10000, 20000, 50000, 51000, 75000, 80000, 85000, 86000):
        add(f'geometric_{m}m', D(m), 'geometric_anchor', 'USSA76 lower equations')
    for i, (h_m, _) in enumerate(GEOPOTENTIAL_LAYERS):
        z_m = geopotential_to_geometric(h_m)
        if i == 0:
            continue
        add(f'layer{i}_exact_geopotential_base', z_m, 'geopotential_layer_base', 'USSA76 Table 4')
        for direction, sign in (('below', -1), ('above', 1)):
            z_other = z_m + D(sign) * D('0.000001')
            add(f'layer{i}_{direction}_1micrometre', z_other, 'boundary_bracket', 'USSA76 Table 4; BBTC test convention')
    for z_m, ratio in MOLECULAR_WEIGHT_GEOMETRIC_KNOTS:
        add(f'table8_{int(z_m)}m', z_m, 'table8_geometric_knot', 'USSA76 Table 8 right-hand geometric columns')
        assert evaluate_lower(z_m).molecular_weight_ratio == ratio
    for z_m in (D('80250'), D('82750'), D('85750')):
        add(f'interpolated_{int(z_m)}m', z_m, 'proposed_interpolation', 'BBTC proposed linear geometric interpolation')
    add('endpoint_86km_below_1micrometre', D('86000') - D('0.000001'), 'boundary_bracket', 'USSA76 86 km endpoint')
    return tuple(cases.values())


def rows() -> list[tuple[str, ...]]:
    output = []
    for case_id, z_m, case_kind, source in create_cases():
        state = evaluate_lower(z_m)
        output.append((
            case_id, str(z_m), _precision_string(state.geopotential_altitude_m),
            _precision_string(state.molecular_temperature_k),
            _precision_string(state.molecular_weight_ratio),
            _precision_string(state.kinetic_temperature_k),
            _precision_string(state.pressure_pa),
            _precision_string(state.density_kg_per_m3),
            _precision_string(state.formal_speed_of_sound_m_per_s),
            str(state.layer_index), case_kind, source,
        ))
    return output


def generate_csv() -> str:
    import io
    buffer = io.StringIO(newline='')
    writer = csv.writer(buffer, lineterminator='\n')
    writer.writerow(CSV_HEADER)
    writer.writerows(rows())
    return buffer.getvalue()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify', action='store_true', help='check committed oracle CSV byte-for-byte')
    parser.add_argument('--write', action='store_true', help='write oracle CSV explicitly')
    args = parser.parse_args()
    if args.verify == args.write:
        parser.error('choose exactly one of --verify or --write')
    path = Path(__file__).with_name('reference_checkpoints.csv')
    data = generate_csv()
    if args.verify:
        if not path.is_file() or path.read_bytes() != data.encode('utf-8'):
            raise SystemExit('FAIL: reference_checkpoints.csv differs from generated values')
        print(f'PASS: oracle CSV matches exactly ({len(rows())} reference cases)')
    else:
        path.write_text(data, encoding='utf-8', newline='')
        print(f'Wrote {len(rows())} independent equation-based cases to {path}')


if __name__ == '__main__':
    main()
