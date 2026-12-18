# Continuity Audit — Acceptance Review Notes

**State:** evidence pending local reproduction; no production algorithm accepted.

## Proposed decision gates after running the audit

1. **Classification:** Accept the ideal-exact-native-input boundary-selection
   rule established by the rational-boundary audit, implemented with verified
   representation-specific upward transition thresholds. In particular, never
   round the exact boundary to nearest and assume it is a correct threshold.
2. **Continuity:** Identify residual jumps across each internal transition and
   check whether either pressure or density spuriously increases. Examine
   individual adjacent outputs if a row indicates an increase.
3. **Algorithm choice:** Favor fixed layer-base pressure states for `float` and
   `double` given the broader stress evidence, but consider a different
   path for `long double` if a single strategy has unacceptable regressions.
   Avoid promoting `log_ratio`, which has consistently regressed in prior tests.
4. **Tolerances:** State *provisional* precision- and quantity-specific limits
   as absolute/relative/ULP comparisons against the independent reference,
   justified by a selected algorithm and a bounded portability margin.
   Accept only after the exact-input boundary rule is implemented and retested.
5. **Final review:** Keep the historical source/table uncertainty distinct
   from the implementation's computational error. Formal high-altitude sound
   speed must not be interpreted as proof of continuum applicability.

### Evidence interpretation caution

Do not infer a physical jump from a native output sign alone. Near a transition,
subtract the model's independently calculated change over the *same two* native
input altitudes to isolate excess numerical jump. A one-ULP wobble in pressure
can be larger than the physically expected pressure change between adjacent
binary64 altitudes.

A successful `--verify` run means the diagnostic reproduces. It is not, by
itself, evidence that a final accepted implementation meets specified limits.

## Findings on initial local build (GCC / Clang)

The numerical run against the verified source artifacts produced all 864
expected summary rows. For each native family, the largest observed
pointwise error and the largest *transition jump residual* (all quantities,
compiler/optimization variants combined) were:

| Strategy | Family | Worst pointwise ULP | Worst jump residual ULP |
|---|---|---:|---:|
| V1 | float | 9.97 | 7.95 |
| V1 | double | 24.13 | 7.14 |
| V1 | long double | 16.81 | 20.18 |
| V2 log-ratio | float | 15.36 | 5.95 |
| V2 log-ratio | double | 36.13 | 9.89 |
| V2 log-ratio | long double | 20.66 | 20.18 |
| V2 fixed bases | float | 7.97 | 7.95 |
| V2 fixed bases | double | 8.79 | 7.94 |
| V2 fixed bases | long double | 13.81 | 20.18 |

**Actionable finding:** The fixed-boundary `double` implementation reports
pressure immediately **above** its previous representable output at the
*11,000 m geopotential* layer transition. This was reproduced with both GCC
and Clang, at `-O0` and `-O2`. The excess two-point jump residual was about
2.78 ULP, even though the true standard-atmosphere pressure decreases.
All other sampled algorithm/family/boundary transitions had no upward
pressure or density step in the tested toolchain combinations.

The four observations are repeated compiler/configuration reproductions of
**one specific boundary condition**, not four independent physical defects.
This is enough to **block accepting the current fixed-base `double` variant
under a strict nonincreasing-pressure contract** until the cause is corrected
and retested. It does not imply any macros, floating-point source rounding,
or the precomputed boundary values are inherently invalid. The likely issue
is a small mismatch between the preceding layer's rounded computed pressure
and the next layer's independently rounded base value; that causal hypothesis
needs a focused trace before assigning a remedy.

The exact-input layer-selection rule remains a *separate* semantic requirement:
this audit leaves the existing evaluators unchanged and does not fix the
previously documented native-H classification discrepancies.
