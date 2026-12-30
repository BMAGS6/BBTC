# Trajectory Validation 1 — Constant-atmosphere numerical validation

**Status:** validation plan and harness; results to be recorded after running
`tools/validation/validate_trajectory.py`.

> Last updated: December 30th, 2026, 3:36AM

## Purpose

This milestone establishes that the current `bbtc trajectory` facade
integrates the intended equations correctly. It does this in two layers:

1. **Numerical validation** — an independent Python RK4 solver implements
   the same physics and is compared sample-by-sample against the engine's
   CSV output. Agreement at roundoff level proves the engine's numerical
   implementation is correct.
2. **Model-fidelity check** — the independent solver is compared against a
   published manufacturer trajectory table. Differences are expected and
   reported, because the current engine is a zero-yaw, fixed-attitude drag
   model with no weathercocking, wind, or spin.

## Case

Hornady .308 Win 168 gr ELD Match, G7 BC 0.263 (banded), MV 2700 fps,
sight height 1.5 in, 100 yd zero. Published dope card: `taluscamo.com`
zero-target-builder, data checked 2026-10-10. Drop and velocity are
published at 50-yd intervals from 100 to 1000 yd; the validation compares
100–500 yd.

## Engine physics being replicated

The independent solver reproduces exactly what the current facade does:

- constant atmosphere: density 1.225 kg/m³, sound speed 340 m/s;
- initial body +X aligned with the launch direction from elevation and
  azimuth;
- drag coefficient `Cd_actual = i * Cd_G7(Mach)`, with
  `i = SD / BC` and `SD = mass / diameter²`;
- drag force along the **fixed body +X axis**, not opposite velocity;
- gravity along world -Z at 9.80665 m/s²;
- classical RK4 with step equal to the sample interval;
- termination when position z < ground, time ≥ max time, or horizontal
  range ≥ max distance, checked after each sample.

The fixed-axis drag direction is the defining modeling limitation: the
engine has no aerodynamic moments, so the projectile does not
weathercock. The validation must match this exactly; the external
comparison quantifies the resulting difference from a real trajectory.

## How to run

Build the CLI, then:

```bash
python3 tools/validation/validate_trajectory.py \
    --bbtc build-gcc-Debug/apps/bbtc/bbtc \
    --drag-table drag_function_tables/G7.csv \
    --report docs/validation/trajectory_validation_1.json
```

The script prints a JSON report and exits 0 if the engine/reference
maximum relative error is at most `1e-8` for every compared field.

## Expected numerical result

Because both implementations use double-precision RK4 with the same step
and the same equations, the maximum relative error should be at or below
`1e-8` (in practice likely `1e-12` or better). A value above `1e-8`
indicates a real discrepancy and should be investigated before
accepting the milestone.

## External comparison

The published dope card uses a full trajectory model (weathercocking,
possibly a velocity-banded BC, and manufacturer-specific drag data). The
current engine does not, so differences in drop and velocity are expected
and will grow with range. The report includes per-range differences; they
are recorded as model-fidelity evidence, not as validation failures.

## Results

Run date: 2026-12-30, all four configurations (GCC 16.2.1 and Clang 23.1.7, Debug and Release).
Reports committed at
`docs/validation/trajectory_validation_1.json`
and `docs/validation/trajectory_validation_1_{gcc,clang_{Debug,Release}.json`.

### Case solved

- Form factor `i = SD / BC = 0.9619534581267046`

- Elevation for 100 yd zero: `0.06440226913935597°`

- Sample count: 1002 (1000 RK4 steps at 0.005 s plus the initial sample)

- Flight terminated at max-time (5 s); the projectile never crossed ground,
  as expected for a near-horizontal trajectory

The elevation is tiny because the 100 yd zero at sight height 1.5 in above bore
requires only the slight upward correction that counteracts gravity drop at
that range.

### Engine vs. independent reference

| Field            | Max relative error |
| :--------------- | :----------------- |
| position x       | 2.69e-16           |
| position y       | 0 (exact)          |
| position z       | 1.72e-14           |
| velocity x       | 2.34e-16           |
| velocity y       | 0 (exact)          |
| velocity z       | 1.54e-15           |
| mach             | 5.75e-16           |
| drag coefficient | 1.63e-15           |
| dynamic pressure | 9.12e-16           |

Every field is at machine-epsilon level. The largest is position
z at `1.72e-14`, consistent with accumulated position rounding over 1000 RK4
steps in two independent implementations — not a physics discrepancy.
The two zeros on y are exact: with azimuth = 0°, the y-component is zero
by construction and both implementations produce exactly the same value.

**Acceptance threshold**: `1e-8` relative.
**Observed maximum**: `1.72e-14` relative.
**Margin**: ~6 orders of magnitude (specifically 581,395.348837209 times).

**Cross-configuration result**: all four reports (`gcc_Debug`, `gcc_Release`,
`clang_Debug`, `clang_Release`) are bit-identical to the last digit
of every field. No FMA contraction or optimization-order sensitivity in the
current physics. This is a stronger statement than "passes in all four
configurations" — the code is deterministic with respect to compiler and
optimization level for this workload.

### External comparison against the published Hornady dope card

Hornady .308 Win 168 gr ELD Match, G7 BC 0.263, MV 2700 fps, sight height
1.5 in, 100 yd zero.
Published values from the Hornady dope card (taluscamo.com zero-target-builder,
data checked 2026-10-10).

| Range (yd) | Published drop (in) | Reference drop (in)   | Δ drop (in) | Published fps | Reference fps | Δ fps  |
| ---------- | ------------------- | --------------------- | ----------- | ------------- | ------------- | ------ |
| 100        | 0.0                 | −0.0001               | −0.0001     | 2527          | 2527.0        | +0.002 |
| 150        | −1.2                | −1.36                 | −0.16       | 2443          | 2442.8        | −0.17  |
| 200        | −4.0                | −4.32                 | −0.32       | 2360          | 2360.3        | +0.27  |
| 250        | −8.2                | −9.03                 | −0.83       | 2278          | 2279.3        | +1.33  |
| 300        | −14.2               | −15.70                | −1.50       | 2197          | 2200.1        | +3.07  |
| 350        | −21.9               | −24.50                | −2.60       | 2118          | 2122.5        | +4.50  |
| 400        | −31.6               | −35.67                | −4.07       | 2040          | 2046.5        | +6.54  |
| 450        | −43.3               | −49.45                | −6.15       | 1962          | 1972.1        | +10.08 |
| 500        | −57.4               | −66.11                | −8.71       | 1886          | 1899.0        | +13.02 |

### Interpretation

**At 100 yards, the reference matches the published value to four decimal places**.
That is the range at which the sight is zeroed, so the trajectory is by
construction close to the sight line and the published card is exact by
definition. The small residual (−0.0001 in) is the difference between
"exactly zero at 100 yd" and the discrete sample closest to that range.

**The gap grows monotonically with range and is systematic in direction**:
the reference drops more than published and ends up slightly faster
than published.
Neither direction is trivially explained by any single known limitation
of the current model:

- Weathercocking alone predicts slightly less drop for a real trajectory
  (drag vector follows velocity, so late-flight drag has a small upward component
  the current model does not have), consistent with the observed drop direction.
  But the magnitude (8.7 in at 500 yd) is larger than a weathercocking-only
  estimate would produce — weathercocking alone likely accounts for a minority
  of the observed gap.

- Velocity-banded BC and the difference between a G-function model and
  Hornady's published calculation (which is typically 4DOF-based,
  not G-function-based) are candidates for most of the residual.

- Spin, Magnus, Coriolis, and other effects not modeled at all contribute
  some fraction.

The "drops more and goes faster" pattern is worth flagging for Aerodynamic-1:
it is not what a naive "real trajectory loses more velocity" intuition would
predict, and the fact that no single modeled effect explains it means
Aerodynamic-1 should be designed to address the full set (drag direction,
banding, spin, small vertical contributions) rather than weathercocking alone.
The validation gives us an acceptance criterion: after Aerodynamic-1,
the reference-vs-published gap should shrink substantially at all ranges —
and the drop and velocity gaps should both move in the "toward published"
direction.

### What this establishes

1. **The engine's numerical implementation is correct**.
   The independent reference solver agrees to machine precision on every field.
   Any future regression in the RK4, drag force, state propagation,
   export formatting, or CLI argument handling will produce
   a validation failure.

2. **The engine is a faithful implementation of its declared model**.
   The declared model is: constant atmosphere, axial drag from a G-function with
   form factor, fixed body attitude, gravity.
   The engine computes that trajectory correctly.

3. **The gap to real-flight behavior is quantified but not yet decomposed**.
   8.7 inches of extra drop and 13 feet per second of extra retained velocity
   at 500 yards is the acceptance target for future physics milestones.

4. **The current physics is insensitive to compiler or optimization level**.
   Bit-identical output across GCC/Clang × Debug/Release is an unusually
   strong determinism guarantee and worth maintaining through future changes.

## Next steps

- Atmosphere-1: add an optional atmosphere_provider to the
  trajectory input so the facade can consume the existing USSA76 A1
  provider. Validate A1 outputs against the USSA76 standard tables and
  compare constant-atmosphere vs USSA76 trajectories.

- Aerodynamic-1: transverse forces and moments; this is the milestone
  that removes the fixed-attitude limitation.
