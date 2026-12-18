# EB5.2 A1.3 — Attribution V1 review observations

## Verified on local test platform

- 8 independent baseline/traced pairs: V1 and V2 `boundary_bases`, GCC/Clang,
  `-O0`/`-O2`. All **2,094 normal output lines were byte-for-byte identical**
  between uninstrumented and instrumented evaluators in every build.
- Seven stages, 698 supported inputs per native family/build, 168 stage-error
  summary rows. The additional 24 layer-selection summaries are reproducible.
- The same input's native floating-point value is reconstructed from a
  hexadecimal representation, never demoted through Python `float`.
- V1 layer base pressure shows much larger stage error than V2's immutable
  reference bases. This supports—but does not yet *prove*—the proposed
  interpretation that accumulated base-pressure arithmetic is a leading source
  of the V1 pressure/density errors.
- The final `long double` pressure and density can still regress under fixed
  boundary states, despite more accurate base pressure. That indicates a
  separate contribution from later operations and their rounding; a targeted
  sensitivity or counterfactual experiment is needed before attributing cause.

## Newly visible boundary-selection effect

Near an exact geopotential boundary, binary rounding of the conversion
`H = R_e * Z / (R_e + Z)` can move an input across the layer-selection
comparison even when the independent 70-digit Decimal value lies on the other
side. On our x86 test environment the selected supported stress cases include:

| Family | Layer-selection disagreements per 698 cases |
|---|---:|
| `float` | 3 |
| `double` | 2 |
| `long double` | 1 |

These are present in **both** V1 and fixed-boundary versions across the tested
compiler configurations. They are not automatically violations of a frozen
contract, because we have not yet selected the exact boundary comparison
convention for rounded native inputs. They **must not** be hidden in a gross
base-pressure error maximum. The independent oracle's layer number should not
be substituted silently for the layer actually selected by the C program.

## Why A1 acceptance is still pending

1. We have not accepted a numerical rule for exact source geopotential layer
   transitions (including how to handle representational differences).
2. We have not separated mathematical-model tabular rounding, algorithmic
   error, and actual floating-point implementation error into enforceable
   per-family and per-output tolerances.
3. Native library and ABI behavior require portability checks beyond our
   current x86 GCC/Clang environment.
4. Upper atmospheric model A2 is a separate scientific acceptance task.
5. No final production BBTC integration or authoritative contract merge occurs
   in this experiment.

## Recommended next experiment

Test the **boundary conversion/selection rule** and run controlled
counterfactuals (for example, the same ideal boundary pressure with the native
altitude and the same native pressure law). This will help isolate whether
remaining fixed-base pressure errors arise mostly from altitude conversion,
`log1p`/`exp`, or final arithmetic. Design around the accepted convention and
then freeze scientific/numerical tolerances; do not create endless variants.
