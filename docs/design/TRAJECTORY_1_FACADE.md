# Trajectory-1 — Trajectory facade and library export

**Status:** public trajectory facade over EB3.5 + B11; CSV/TSV/JSON export.
**Expected base:** after Drag-1b4 (ba0dc60).
**Public API:** `trajectory.h`, `trajectory_export.h`.

## Why this milestone exists

Drag-1b4 wired reference drag into the EB3.5 aerodynamic-coefficient-provider
boundary, so a caller can drive the integrator (EB0.1-B11 RK4) with a
physically-grounded drag model. But doing so today requires wiring the
whole stack manually: build the coefficient provider, wrap it in an inertial
aerodynamic provider config, wrap that in a B10 derivative provider, and
step the RK4 loop yourself with termination checks and sample bookkeeping.

Trajectory-1 wraps this into one function:

```c
bbtc_eb_trajectory_run_double(&input, samples, capacity, &result);
```

The caller provides projectile + model + form factor + launch conditions +
atmosphere + reference frame, gets back a sample array and a result record.
No provider wiring needed.

Trajectory-1 also adds text export (`trajectory_export.h`) so a trajectory
can be written to CSV, TSV, or JSON through a caller-provided callback.
The library remains I/O-free; the callback can write to stdout, a file,
a memory buffer, or a game log.

## Scope

The facade exposes the current physics exactly:

- axial-only zero-yaw drag from a reference Cd(Mach) model (Drag-1b4),

- gravity from the reference-frame sample, and

- 6DOF rigid-body dynamics from EB1.1.

It adds no transverse forces, no moments, no spin effects, and no
position-varying atmosphere. A future milestone that adds a
transverse/moment aerodynamic model would extend the physics without
changing the facade's contract.

The initial orientation aligns body +X with the launch direction. During
flight, the current physics does not realign the body to velocity
(no aerodynamic moments), so the angle of attack grows as gravity pulls
the velocity down. The applicability flags report this honestly: initially
NONE_REPORTED (body +X aligns with velocity), later
REQUESTED_EFFECT_APPROXIMATED (nonzero α).

## Precision

Three native-precision entry points exist. The `float` and `long double`
implementations currently delegate through the `double` implementation
with field-by-field conversion. Consequences:

- `float`: precision is preserved exactly (every finite float is
  exactly representable as double).

- `long double`: values with precision beyond `double` are rounded.
  This is a documented limitation of Trajectory-1, NOT a silent bug. A
  future milestone can supply genuine native-long-double implementations.

This is called out in the source file comment and in this document.

## Sample cadence

`sample_interval_s` is both the integration step and the sample cadence.
One RK4 step -> one sample. The final sample may occur slightly past
`max_time_s` because RK4 does not split steps; `result.flight_time_s`
reports the actual final time.

Termination

- `GROUND_IMPACT`: `state.position_m.z < input->ground_z_m`.

- `MAX_TIME_REACHED`: `state.time_s >= input->max_time_s`.

- `MAX_DISTANCE_REACHED`: horizontal distance from origin ≥ `max_distance`.

- `SAMPLE_BUFFER_FULL`: caller's buffer filled first.

- `INTEGRATION_FAILED`: the integrator returned a non-success status.

- `NOT_RUN`: validation failed or setup aborted before integration.

Return status

- `SUCCESS` with a normal termination: trajectory completed.

- `SUCCESS` with `INTEGRATION_FAILED`: trajectory ran and integration
  stopped early. The caller should inspect `result.termination` and can
  inspect `result.final_state` for the last valid state.

 - Non-`SUCCESS` with `NOT_RUN`: validation or setup failed. The specific
   error code tells the caller what.

## Export

`trajectory_export.h` provides three formats:

- **CSV**: header row + one row per sample, comma-separated.

- **TSV**: header row + one row per sample, tab-separated.

- **JSON**: array of objects, one per sample.

Precision: `%.17g` for `double`, `%.9g` for `float`, `%.21Lg` for `long double`.
Enough to round-trip the sample data through a text file and back into
the same binary representation.

The exporter is callback-based (no I/O, no allocation beyond stack
buffers). The callback's contract: consume a chunk of text, return
SUCCESS or abort the export.

## What it does NOT do

- CLI. That's Trajectory-2.

- True physics validation against published tables. That's a
  Trajectory-3 campaign with known BCs and reference values.

- Transverse forces, moments, spin effects.

- Position-varying atmosphere, wind.

- Trajectory optimization or sighting solvers.

## Tests

- `tests/test_eb_trajectory.c`: vacuum trajectory matches analytic
  parabola (max height, flight time, range within 1%); drag shortens
  max height and range; buffer-full, max-time, max-distance termination;
  invalid input rejection; termination string helper.

- `tests/test_eb_trajectory_cpp.cpp`: C++11 linkage and signature
  verification.

- `tests/test_eb_trajectory_export.c`: CSV/TSV/JSON output sanity,
  null-arg rejection, zero-sample handling.

## What to watch for

If the vacuum analytic test fails, the most likely cause is the
orientation construction from elevation and azimuth: if the quaternion
isn't exactly "body X = launch direction," the drag model will
immediately see nonzero alpha and (for the vacuum case) the FK4
angular-velocity won't stay zero due to the aerodynamic moment... wait,
no, we don't have moments. So the orientation would just be an unusual
"zero alpha" report. The analytic test would still pass because the
forces are still axial.

Actually, the vacuum test can only fail if gravity isn't being applied
or the initial velocity is wrong. Both are simple to diagnose.

If the drag test shows drag_result.max_range_m >= vac_result.max_range_m,
the drag model isn't reducing the trajectory — likely a sign error in
`force_x_coefficient` or a config issue with `form_factor`.

Deferred

- Native-long-double implementation (currently delegates through double).

- CLI.

- Physics validation against published BC tables.

- A `bbtc_eb_trajectory_run_raw_state` variant that takes a fully-formed
  initial state (position, velocity, orientation, angular velocity) rather
  than elevation/azimuth. Useful for game integration where the state is
  already known from the host engine.

- Position-varying atmosphere/wind.

- Trajectory optimization / sighting solvers.
