# EB5.2 A1.3 — Native C23 Evaluation Review, Candidate V1

**Status: unaccepted numerical research, not a change to the master contract.**

## Questions answered by the experiment

1. Can separate, readable, explicitly implemented C23 float/double/long-double
   algorithms reproduce the existing USSA76 lower reference on exact binary
   inputs? **Yes** in the tested Linux toolchain configurations, with measured
   finite errors; the exact magnitudes are in `numerical_report.csv` after run.
2. Does the candidate preserve deterministic nonfinite/domain diagnostics and
   transactional zero output? **Yes** in the tested cases; the driver tests
   nullable output and NaN/infinity/exterior boundaries separately.
3. Does optimization `-O2` change results? The initial laboratory run on
   GCC 14.2 and Clang 17 reported identical numerical summary records between
   `-O0` and `-O2`. That is **not** a portability guarantee.
4. Are `long double` outputs computed natively? The separate long-double source
   uses long-double constants, `expl`, `log1pl` and `sqrtl`; the C driver prints
   exact `%La` values. Actual target ABI is verified against the native oracle.
5. Is this model physically correct across the entire 0–1000 km goal?
   **No.** It only covers the dry lower reference through 86 km. The user- and
   data-driven humid atmosphere and species-resolved upper atmosphere remain
   independent contract work.

## First measurement (illustrative, *not* acceptance thresholds)

Local environment: Debian Linux build container, GCC 14.2, Clang 17,
`FLT_MANT_DIG=24`, `DBL_MANT_DIG=53`, `LDBL_MANT_DIG=64`.

| Family | Largest observed error across 4 outputs and 4 compiler profiles |
|---|---:|
| float | 22.3166 ULP |
| double | 37.0659 ULP |
| long double | 16.8143 ULP |

The largest errors generally arise in pressure and density, where repeated
layer-base integration and transcendental functions accumulate rounding.
Source data precision and *physical* model uncertainty must be assessed
separately. No attempt has been made to label this implementation correctly
rounded or best possible; further algorithmic improvement is encouraged.

Compared with a direct `pow*` pressure expression, using `log1p*` plus `exp*`
improved the worst observed errors in this initial local environment. This is
empirical, and results may differ on another math library or platform.

## Known limitations and safeguards

- Every sample recomputes the source-defined layer-base chain. This favors
  auditability but is not performance-ready for repeated projectile stepping.
  A later accepted model may use precomputed immutable layer-base states.
- The C driver is a research harness, not a stable public CLI. It parses
  exact binary input strings and emits exact binary output strings.
- The 0.1% gross-discrepancy alarm is diagnostic only, not a numerical
  acceptance gate. It must never be quoted as the accepted BBTC tolerance.
- Only the dry reference is calculated. The prototype has no weather,
  humidity, winds, external datasets, game-specific types, or network access.
- Values in the nominal standard are not measurements of present-day weather.
- Formal speed of sound may be mathematically evaluated at the top of the
  lower reference without implying applicability of continuum flow theory.
- The upstream source's kinetic/molecular temperature distinction is enforced
  in the arithmetic and explicitly documented.
- No repository master contract, EB5.1 API, or BBTC production source is
  changed by installation or testing of this experiment.

## Recommended review gate

Preserve these results as *candidate evidence* in the EB5.2 research branch
after they are replicated on the user's machine. Continue with equation
stability/sensitivity checks and sanitizer runs before freezing A1.3
family- and output-specific numerical tolerances in the master contract.
