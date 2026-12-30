# Trajectory-2 — bbtc command-line program

**Status:** CLI executable over the Trajectory-1 facade and Drag-1b3c
built-in APIs.
**Expected base:** after Trajectory-1.
**New target:** `bbtc_cli` CMake target with `OUTPUT_NAME bbtc` (the binary
is called `bbtc`; the target name avoids the collision with the `bbtc`
library target).

## Why this milestone exists

Trajectory-1 exposed a single-call trajectory runner from the library. That
is usable from C but cumbersome from a shell. Trajectory-2 wraps the
facade and the drag inspection APIs into a small CLI so the physics can be
exercised, eyeballed against published tables, and piped into plotting
tools without writing any C.

## Commands

### `bbtc trajectory`

Runs a trajectory and exports the samples.

```sh
bbtc trajectory
--model G7
--bc 0.315
--mass 0.01089 --diameter 0.00782
--mv 823 --elevation-deg 5
--max-time 5 --sample-interval 0.5
--format csv --output traj.csv
```


Output: samples go to `--output FILE` if given, else stdout. A
human-readable summary goes to stderr if `--output` was given (or
`--summary` was forced), unless `--quiet`.

Units:
- mass: kg (or `--mass-gr` for grains)
- diameter: m (or `--diameter-in` for inches)
- muzzle velocity: m/s
- BC: lb/in² by default (`--bc-unit kg-m2` for SI)
- gravity: m/s²
- angles: degrees (`--elevation-deg`) or radians (`--elevation-rad`)
- distances: m
- time: s

The `--bc` path computes `SD = mass / diameter²`, converts BC to kg/m²
if needed, and calls `bbtc_eb_reference_drag_form_factor_double` to
derive the form factor. `--form-factor` bypasses this.

`--atmosphere std` (default) uses ISA sea level (288.15 K, 101325 Pa,
1.225 kg/m³, 340 m/s). `--atmosphere vacuum` sets density, pressure,
and sound speed to zero (retaining positive temperature). Individual
fields can be overridden with `--temperature`, `--pressure`,
`--density`, `--sound-speed`.

Initial inertia is approximated as axisymmetric: roll moment `m*r²/2`,
pitch and yaw moments `m*r²*0.4` (solid cylinder). These are reasonable
defaults for a first trajectory calculation; a caller who needs exact
inertia is expected to use the library directly.

### `bbtc drag list`

```sh
bbtc drag list
```

Prints a table of the ten catalog identities with status, record count,
Mach range, and quantity. GL shows as "excluded" and quantity "historical G".

### `bbtc drag eval`

```sh
bbtc drag eval --model G7 --mach 2.5
```


Prints `G7  Cd(2.5) = 0.1187` (colored). With `--format json`:
`{"model": "G7", "mach": 2.5, "cd": 0.1187}`. With `--format csv`:
header row plus one data row.

Out-of-range Mach reports the domain and returns exit code 2.
GL is rejected at the model-availability check with exit code 2.

### `bbtc drag view`

```sh
bbtc drag view --model G7 --format csv
```


Dumps the built-in Mach/Cd nodes. Default format is CSV; `--format json`
gives a JSON array.

### Global flags

- `bbtc --help` / `bbtc -h` / `bbtc help` — global help
- `bbtc --version` / `bbtc -V` / `bbtc version` — version string

## ANSI color

The CLI colors:
- section headers in bold
- "qualified" models in green, "excluded" in dim
- successful terminations in green, failed in red
- error messages with a red `error:` prefix
- warning messages with a yellow `warning:` prefix

Color is enabled only when:
- the output stream (stderr for errors/summary) is a terminal, OR
- `--color=always` is given

`--color=never` disables colors unconditionally. `NO_COLOR` env var
(nonempty) also disables colors, honoring the standard convention.

Sample output (CSV/TSV/JSON) is never colored: it is data, not human
output. Only the summary and error paths emit ANSI codes.

## Argument parser

Hand-rolled, no external dependencies. Supports:
- `--key value` — value follows if it doesn't look like an option
- `--key=value` — explicit value, always works
- `--key` — flag, value is NULL
- Negative numbers as values work: `--origin-z -100`
- Long options only; short options `-h`/`-V` are recognized as flags

Values that themselves start with `--` must use `--key=--value`.

## Exit codes

- 0: success
- 1: usage error (bad command-line arguments)
- 2: runtime error (validation failed, simulation failed)
- 3: I/O error (could not open/write output file)

## What's not included

- Install target: the library itself does not have one yet, so the CLI
  does not install either. Both are deferred to a packaging milestone.
- Config files: everything is command-line flags.
- Shell completion scripts.
- Content-level test verification: the CLI tests check exit codes.
  Verifying that `drag eval --model G7 --mach 2.5` produces the exact
  string `G7  Cd(2.5) = 0.1187` would require a shell-script test; a
  future milestone can add it if a regression slips through.
- Native long-double CLI path: the CLI uses the double facade only
  (matches the library's `run_double`, `form_factor_double`,
  `evaluate_double` entry points). Long-double CLI entry points are not
  exposed.
