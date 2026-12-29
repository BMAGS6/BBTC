# Drag-1b4 — Reference-drag aerodynamic coefficient provider

**Status:** implemented coefficient provider backed by Drag-1b3c built-ins.
**Expected base:** Drag-1b3c commit (f5090d8 + Drag-1b3c).
**Production API added:** `bbtc_eb_reference_drag_provider_*`,
`bbtc_eb_reference_drag_form_factor_*`.

## Why this milestone exists

Drag-1b3c made the nine historical Cd/Mach reference datasets available
at runtime through a clean `view`/`evaluate` API. That API is a natural
building block but does not itself produce an aerodynamic force. The
EB3.5 aerodynamic-coefficient-provider boundary does produce forces (via
EB3.4 dimensionalization), and the EB3.5 inertial aerodynamic composition
already consumes that boundary to yield a full rigid-body derivative.

This milestone fills the gap: it provides a coefficient provider that
looks up Cd(Mach) from the Drag-1b3c built-ins, applies a caller-supplied
form factor, and produces a six-component coefficient record compatible
with the rest of EB3.5. It introduces no new interpolation, no new
physics, and no new atmospheric or kinematic code.

## Physical scope: axial drag at zero yaw

The G1, G2, G5, G6, G7, G8, GI, GS, and RA4 reference curves tabulate a
single quantity: the zero-yaw axial drag coefficient as a function of
Mach. They do not carry transverse-force, normal-force, or moment
information. The provider's coefficient result is therefore exactly:

    C_X = -form_factor * Cd_reference(Mach)
    C_Y = 0
    C_Z = 0
    C_l = 0
    C_m = 0
    C_n = 0

The negative sign on C_X follows the frozen body-axis convention:
body +X is forward, so an axial drag force that opposes forward motion
must have a negative X coefficient. This matches the
`F_body = q * S_ref * (C_X, C_Y, C_Z)` relation that EB3.4 applies.

The provider is an AXIAL-ONLY, ZERO-YAW drag model. It is the physics
the reference data actually justifies, no more. A caller who wants a
six-degree-of-freedom aerodynamic model with transverse forces and
moments needs a higher-fidelity model (a future milestone).

## Applicability flags

The generic provider callback receives the current aerodynamic angles
(angle of attack and sideslip, via EB3.2). The provider uses them to
report applicability honestly:

- **Zero angles** (`alpha == 0 && beta == 0`): the zero-yaw model is
  used in exactly the regime it was defined for. The returned result
  carries `BBTC_APPLICABILITY_NONE_REPORTED`.

- **Nonzero angles** (`alpha != 0 || beta != 0`): the state has left
  the zero-yaw regime. Axial drag is now approximate (to second order
  in the angles for a symmetric body), and the five transverse/moment
  coefficients are being reported as zero even though a real body would
  have nonzero values. The returned result carries
  `BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED`.

There is **no alpha/beta threshold**. The condition is binary. This is
deliberate: the reference data does not justify picking a specific
threshold, and BBTC's discipline is to avoid inventing numerical
thresholds not backed by physical or empirical evidence.

Note that in real flight, gravity drops the velocity vector relative to
the body almost immediately after launch, so alpha becomes nonzero at
once. The flag will therefore fire for essentially the entire
trajectory. That is correct: the zero-yaw model is approximate for
essentially the entire trajectory.

Why `REQUESTED_EFFECT_APPROXIMATED` and not `ASSUMPTIONS_MATERIALLY_STRESSED`
or `MODEL_COMBINATION_UNVALIDATED`:

- `REQUESTED_EFFECT_APPROXIMATED` is "an approximation was used in place
  of a requested physical effect." That is literally what happens: the
  flight-dynamics pipeline asked for a six-component coefficient set and
  this provider approximates five of the six as zero.
- `ASSUMPTIONS_MATERIALLY_STRESSED` implies a threshold beyond which an
  assumption is "materially" violated. There is no such threshold here:
  the model is exact at zero yaw and approximate at any nonzero yaw.
  Picking a threshold would be an unsupported physics claim.
- `MODEL_COMBINATION_UNVALIDATED` refers to combinations of otherwise-
  validated models. The reference drag curves are validated (1b0/1b3a),
  and the integrator is validated; what is approximated is specifically
  the transverse/moment channel.

## Form-factor convention

The provider config carries a dimensionless form factor `i`, with

    Cd_actual(Mach) = i * Cd_reference(Mach).

This is the only coefficient convention the reference data supports.
Ballistic coefficient BC is related to form factor by

    BC = SD / i       =>       i = SD / BC

where SD is sectional density (`mass / diameter^2`) in the matching
units. The helper `bbtc_eb_reference_drag_form_factor_<family>` computes
`i` from SI inputs (kg/m²). The BC supplied to that helper MUST be
relative to the same reference model the provider will use. BC is
model-relative; converting a G1 BC to a G7 BC requires the reference
curves and a Mach-dependent conversion point and is not performed by
this helper or by the provider. Traditional lb/in² BCs must be
converted to kg/m² first (multiply by 703.069579639...).

## Precision handling

Each precision family (`float`, `double`, `long double`) has its own
config struct, bind function, callback, and form-factor helper. No
precision is derived from another by casting. In particular, long double
arithmetic stays in long double throughout the callback.

## Lifetime and ownership

Binding stores a borrowed pointer to the caller's config in the
provider's `context` field, matching the pattern used by
`basic_aerodynamic_model_provider`. The config must outlive the
provider. The provider itself is a value record and may be copied
freely. Callbacks are reentrant while the borrowed config remains
unmodified. There is no allocation, no I/O, and no mutable global.

## Error precedence

For `config_validate_*`:

| Rank | Condition | Status |
|---:|---|---|
| 1 | Null config | `INVALID_ARGUMENT` |
| 2 | Unknown model enum | catalog status (typically `UNSUPPORTED_MODEL_OR_OPTION`) |
| 3 | Model not built-in available (GL) | `UNSUPPORTED_MODEL_OR_OPTION` |
| 4 | Model not qualified | `UNSUPPORTED_MODEL_OR_OPTION` |
| 5 | Form factor NaN | `NAN_INPUT` |
| 6 | Form factor infinite | `NONFINITE_INPUT` |
| 7 | Form factor <= 0 | `OUTSIDE_DOMAIN` |

For `bind_*`:

| Rank | Condition | Status |
|---:|---|---|
| 1 | Null output | `INVALID_ARGUMENT` |
| 2 | Null config | `INVALID_ARGUMENT` |
| 3 | Config validation failure | as above |

For the provider callback:

| Rank | Condition | Status |
|---:|---|---|
| 1 | Null `out_result` | `INVALID_ARGUMENT` |
| 2 | Null context or angles | `INVALID_ARGUMENT` |
| 3 | Built-in evaluate fails (Mach domain, NaN, Inf, ...) | adapter status |
| 4 | Form-factor multiplication yields nonfinite/nonpositive | `NUMERICAL_FAILURE` |

For `form_factor_*`:

| Rank | Condition | Status |
|---:|---|---|
| 1 | Null output | `INVALID_ARGUMENT` |
| 2 | Either input NaN | `NAN_INPUT` |
| 3 | Either input infinite | `NONFINITE_INPUT` |
| 4 | Either input <= 0 | `OUTSIDE_DOMAIN` |
| 5 | Ratio nonfinite or nonpositive | `NUMERICAL_FAILURE` |

## Regression and acceptance

- `tests/test_eb_reference_drag_provider.c` — unit tests: config
  validation across every qualified model and both GL/unknown rejection
  paths, form-factor NaN/Inf/domain precedence, bind fail-closed,
  callback coefficient shape (C_X = -Cd, others 0), applicability flag
  transitions, out-of-domain transactional output, form-factor helper
  correctness, tri-precision smoke.
- `tests/test_eb_reference_drag_provider_cpp.cpp` — C++11 consumer
  verifying function pointer signatures and real linkage.
- `tests/test_eb_reference_drag_provider_integration.c` — full EB3.5
  composition: reference-drag provider → aerodynamic coefficient
  provider → EB3.5 inertial aerodynamic derivative, verified against
  independently computed drag acceleration and gravity. Also verifies
  applicability flag flip on nonzero angle of attack.
- `tests/CMakeLists.txt` registers all three tests.
- `CMakeLists.txt` adds the new header and source.
- `include/bbtc/external_ballistics.h` exposes the new public header.

## Deferred, intentionally

- Transverse-force and moment models. The reference curves do not
  support them; a higher-fidelity aerodynamic model is a separate
  milestone.
- Ballistic-coefficient conversion between reference models (G1 BC to
  G7 BC). Requires the reference curves and a Mach-dependent conversion
  point; not a two-line ratio.
- Traditional lb/in² BC input. The helper takes SI only; callers convert.
- Ballistic-coefficient-based zeroing / trajectory solvers.
- Autopilot / guidance.
- An immutable pre-validated fast path for the built-in evaluator. Still
  O(n) per call; profile first before optimizing.

## Exit gate

A checked, documented reference-drag coefficient provider exists, backed
by the nine Drag-1b3c built-in datasets, compatible with the EB3.5
coefficient-provider boundary, and composable through EB3.5 into a full
inertial aerodynamic derivative. GL remains excluded. The provider
honestly reports `REQUESTED_EFFECT_APPROXIMATED` whenever the state has
nonzero aerodynamic angles, because the zero-yaw reference data is only
exact at zero yaw.
