# EB5.2 A1 — calculated reference dataset and test report V1

**Status: Provisional scientific evidence, NOT acceptance.** 2026-12-16.

## Reproducible calculation

- Lower atmospheric interval: **0–86,000 m geometric**.
- Arithmetic: Python standard-library `decimal`, **70 significant digits**.
- CSV fields: geometric and geopotential altitude, molecular-scale temperature,
  source molecular-weight ratio, corrected kinetic temperature, pressure,
  density, formal acoustic speed, layer index, provenance and case kind.
- **46 distinct checkpoints**, comprising ordinary geographic heights, all
  six internal geopotential layer boundaries (and ±1 micrometre brackets), all
  13 tabulated geometric molecular-weight knots, three proposed interpolation
  sample points, and the 86 km endpoint/below-endpoint pair.
- The pressure/density/acoustic references are **independently calculated from
  scientific source equations**, not computed by BBTC or CoH. The independent
  published comparisons are separate, rounded PDAS data (six altitudes).

## Sample calculated checkpoint values (rounded for readability)

| Geometric altitude | Molecular Tm (K) | Kinetic T (K) | Pressure (Pa) | Density (kg/m³) | Formal a (m/s) |
|---:|---:|---:|---:|---:|---:|
| 0 km | 288.150000 | 288.150000 | 101325 | 1.224999156 | 340.294108 |
| 10 km | 223.252093 | 223.252093 | 26499.898139 | 0.413510429 | 299.531766 |
| 80 km | 198.638576 | 198.638576 | 1.052474 | 0.00001845803 | 282.538031 |
| 85 km | 188.893174 | 188.835372 | 0.445681 | 0.00000821950 | 275.520076 |
| 86 km | 186.945908 | 186.867204 | 0.373380 | 0.00000695782 | 274.096254 |

All values in the table above are rounded examples of derived reference data.
Refer to `reference_checkpoints.csv` for precise unrounded arithmetic outputs.

## Tests performed

Run `PYTHONDONTWRITEBYTECODE=1 python3 test_oracle.py` to reproduce:

```text
PASS: test_constants_layers_and_knots
PASS: test_geopotential_round_trip_and_continuity
PASS: test_kinetic_vs_molecular_and_86km_boundary
PASS: test_independent_pdas_rounded_crosschecks
PASS: test_reproducibility_and_domain
PASS: test_hydrostatic_differential_relation
PASS: 6 independent test groups (not BBTC production tests)
```

Checks include a local numerical hydrostatic derivative test, geometric to
geopotential round-trip, pressure/temperature layer continuity, correct
80–86 km kinetic-temperature correction, finite input/domain rejection,
secondary published rounded comparisons, and exact CSV regeneration.

**Important limitations:** The bracket points are not native `nextafter` for
C `float`, `double`, or `long double`. The 70-digit calculations are not a
certification of that many scientifically significant digits. The published
cross-check tolerance is not a frozen production implementation tolerance.
The 86 km transition is explicitly left for independent upper-model closure.
This candidate does not verify any projectile or ballistics calculation.

## Proposed next engineering gate

1. Review scanned source typography and 80–86 km molecular-weight data.
2. Confirm selected layer-boundary numerical values independently against the
   source Part 4 tables and record source rounding error budgets.
3. Specify C-native per-family arithmetic tolerances, boundary `nextafter*`
   tests and deterministic diagnostic precedence, including failure zeroing.
4. Agree and record upper-atmosphere overlapping boundary semantics.
5. Incorporate reviewed A1 decisions into the next *consolidated* contract
   candidate, not directly into the sealed master contract.

**Do not commit as an accepted contract, tag as accepted, or modify sealed
EB5.1 API merely because these six calculations/tests pass.**
