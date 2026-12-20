# EB5.2 A1 — Native Numerical Acceptance Candidate V1

> **REVIEW DRAFT — NOT ACCEPTED.** No BBTC production source, EB5.1 seal, authoritative design contract, or API has been changed by this document. The V3 `threshold_fma` implementation is the **preferred experimental candidate**, not a certified universal implementation.
>
> Research branch baseline: `d38495738d6719f4657e36f024ea7ea6b4dac4b5` (`EB5.2: checkpoint corrected A1.3 native evaluator V3`).
> Technical basis: US Standard Atmosphere 1976 lower-region nominal equations and BBTC's independently calculated A1 oracle, native-precision, expanded stress, attribution, exact-boundary, continuity, and corrected-evaluator research packages.

## A. Scope and decision boundary

This draft covers deterministic, dry **USSA76 lower reference atmosphere** evaluation at geometric altitude `0 <= z <= 86,000 m`, using native `float`, `double`, and `long double` computations. Its candidate outputs are kinetic temperature (K), absolute pressure (Pa), mass density (kg/m³), and **formal** sound speed (m/s). It does **not** approve upper-region species, live weather, continuum-flow validity, ballistic trajectories, or a production BBTC integration.

**Recommended algorithm disposition:** prefer V3 `threshold_fma` over the preceding `threshold_only` and iterative-base candidates for final qualification. Do not create a new evaluator solely to improve a reported sample maximum. A change is justified only by failed acceptance criteria, source error, or demonstrated platform defect.

## B. Reproduced evidence — NOT formal error bounds

From committed `EB5_2_A1_3_CORRECTED_EVALUATOR_V3/accuracy_summary.csv`, across GCC and Clang with `-O0` and `-O2`. Each build evaluates 9,300 exact native inputs, of which 9,282 are supported statuses (3,094 per family). Errors compare the nominal-source mathematical oracle at **the represented binary input**, not a decimal input silently converted to another native type.

**Maximum observed error, ULP** (four physical outputs in order):

| Native family | Kinetic temperature | Absolute pressure | Mass density | Formal sound speed |
|---|---:|---:|---:|---:|
| `float` | 1.898 | 8.289 | 6.666 | 1.223 |
| `double` | 1.552 | 9.482 | 4.734 | 1.539 |
| `long_double` | 1.525 | 6.692 | 7.126 | 1.126 |

**Maximum observed relative error**:

| Native family | Kinetic temperature | Absolute pressure | Mass density | Formal sound speed |
|---|---:|---:|---:|---:|
| `float` | 1.476E-7 | 4.969E-7 | 5.146E-7 | 1.161E-7 |
| `double` | 2.002E-16 | 1.064E-15 | 9.048E-16 | 2.973E-16 |
| `long_double` | 1.011E-19 | 3.885E-19 | 4.594E-19 | 1.071E-19 |

V3 recorded 72 threshold-FMA exact-transition records (six internal layers × three native types × four build profiles); no upward pressure or density jumps were observed. The 250-m monotonicity grid also passed. These sampled results do **not** prove globally monotonic output, correct rounding, or all-platform accuracy.

The `fma_pairwise.csv` results also demonstrate that individual cases may regress despite improved maximum errors. An algorithm choice should consider maximum error, distributions, structural correctness, and continuity rather than claim that every evaluated point improved.

## C. Candidate screening targets — explicitly provisional

These are **suggested starting envelopes for holdout qualification**, selected as simple integer-ULP limits above the observed maxima. They are intentionally *not* accepted C library tolerances and **must not** be added to master design contracts or converted into a global correctness claim without further evidence.

| Native family | Kinetic temperature | Absolute pressure | Mass density | Formal sound speed |
|---|---:|---:|---:|---:|
| `float` | 4 | 16 | 16 | 4 |
| `double` | 4 | 16 | 8 | 4 |
| `long_double` | 4 | 16 | 16 | 4 |

Rationale and limits:

1. Temperature and formal acoustics are currently within roughly two ULPs, so 4 ULP is a testable working target, **not** a guarantee implied by the equations.
2. Pressure is the most sensitive native output; 16 ULP is a working test ceiling above the observed worst 9.482 ULP, not a statistically justified percentile or analytical bound.
3. Density follows pressure and molecular-scale temperature; 8–16 ULP are initial testing envelopes depending on the family.
4. An error measured in output ULPs can represent a vastly different absolute/relative error across the domain. Always report **ULP, signed/absolute, and relative error** separately and do not accept a sample merely because one metric passes.
5. Because future `libm` implementations, ABI formats and compilers can differ, candidate screening thresholds may be **revised before acceptance**, not silently relaxed on an unreviewed failure.
6. The independently expected closest representable output has a quantization floor up to 0.5 ULP in round-to-nearest-even. C arithmetic, input approximation, FMA intermediate rounding, and `libm` add further error. Source rounding and actual atmospheric-model error are separate from both.

**Recommendation:** only promote a tolerance after its failure consequence is understood and an independent **holdout** test set, additional toolchains/targets, and a documented numerical error analysis support it. Avoid declaring the derived 'twice the observed maximum' a bound.

## D. Proposed normative semantics, subject to source closure

- **Input coordinate:** geometric altitude in metres, not geopotential. Evaluate the exact already-represented native input; no implicit native-family demotion.
- **Domain:** experimental A1 evaluator accepts both `z = 0` and `z = 86,000 m`, and rejects immediately adjacent out-of-domain natives. Final ownership at exactly 86 km between A1 and A2 **remains a policy decision**; it need not force the A1 direct evaluator to exclude its upper endpoint.
- **Layer choice:** the layer assigned to the exact input by ideal `H(z) = R*z/(R+z)` with `R = 6'356'766 m`; an input exactly at a mathematical internal layer boundary belongs to the upper/new layer. Use upward-rounded native geometric transition thresholds, or an independently proved equivalent algorithm. All six transitions per supported precision must be verified at their exact representable neighbors.
- **Portability:** current research source is guarded for binary32 `float`, binary64 `double`, and 64-significand-bit extended `long double` stored in 16 bytes. It is **not** portable to binary128 or a `long double` alias to `double`. Production needs verified format-specific thresholds or a portable exact-comparison derivation. Failing on an unverified target is preferable to silent wrong-layer selection.
- **Numerical method:** use native-family `fmaf`, `fma`, `fmal` for cancellation-resistant local geopotential offset; do not assume this automatically yields correctly rounded values. Require `FE_TONEAREST` when that assumption is tested, and explicitly exclude `-ffast-math` from the accepted profile unless separately evaluated.
- **Temperature semantics:** output **kinetic** `T = T_m * (M(z)/M0)` above 80 km, while `T_m` is molecular-scale temperature used in the lower pressure, density, and formal-acoustics relations.
- **Density:** `rho = p*M0/(R_star*T_m)`, **not** `p*M0/(R_star*T_kinetic)` in the 80–86 km region.
- **Formal acoustics:** `a = sqrt(gamma*R_star*T_m/M0)` is a source-defined mathematical coefficient, not evidence of continuum acoustic validity at high altitude.
- **Validation:** NaN, infinities, signed zero, negative domain, the upper endpoint and immediate neighbors, NULL output, and exact all-zero failure outputs must have unambiguous status semantics and be tested in all families.
- **Continuity:** evaluate reference-adjusted pressure and density jumps across layer transitions and all Table 8 knots. Preserve physically expected decreases; investigate any observed increase. Avoid output clamps that conceal an incorrect numerical computation. A finite sample cannot prove global monotonicity.

## E. Unresolved scientific questions blocking final A1 acceptance

1. **Table 8 (80–86 km):** the adopted 500-m molecular-mass ratios are printed to six decimal places. Linear interpolation between knots is an **experimental proposal**; verify the primary USSA76 language and decide/document whether interpolation is prescribed, a reasonable BBTC extension, or should be explicitly rejected.
2. **Source-image transcription:** independently verify the suspicious printed/extracted geopotential `H=84,500 m` molar-mass-ratio row before using that row as an oracle. Do not overwrite the confirmed geometric Table 8 knots using a dubious extraction.
3. **86 km model handoff:** distinguish exact geometric 86 km from the rounded geopotential tabular base (~84,852.0 m); define exact 86-km A1/A2 ownership and any smoothing/no-smoothing policy. Rounded `M/M0` from Table 8 yields a kinetic temperature near 186.8672 K; the upper-region reference states 186.8673 K. Do **not** impose a bit-exact match on numbers with different printed precision.
4. **Primary table baseline:** verify independently printed reference rows to their published significant digits, keeping derived pressure-base constants clearly labeled derived rather than purportedly copied from the original table.
5. **Portability strategy:** design native-family threshold construction/dispatch with no silent `long double` demotion; test additional ABIs and `libm` implementations or formally constrain supported targets.
6. **Holdout qualification:** new exact-input vectors, especially very close to the six layer boundaries, 13 Table 8 knots, around 80 km and 86 km, and worst-case stress points; include additional compiler/optimization combinations and an independent error-assessment method.

## F. Acceptance gate and next work sequence

**Gate A1-N1 — Research freeze** (COMPLETE): evidence and V3 research candidate committed at `d384957...`; originals and EB5.1 seal remain unchanged.

**Gate A1-N2 — Source/semantic closure** (BLOCKED): resolve Table 8 interpolation, source-row ambiguity, exact 86 km handoff, source-printed precision.

**Gate A1-N3 — Portable threshold design** (OPEN): prove equivalent exact-native selection on each supported format; build rejection/dispatch tests.

**Gate A1-N4 — Holdout and error bounds** (OPEN): generate independent test vectors; evaluate ULP and relative errors, boundary continuity and exceptional inputs. Compare to provisional screening targets above. A passing test *alone* does not prove a global bound.

**Gate A1-N5 — Candidate acceptance decision** (OPEN): select/document supported ABIs, compiler and floating-point environment, validated error budgets, and remaining caveats. **Only then** integrate accepted text into the cumulative EB5.2 contract candidate; do not amend the sealed EB5.1 contract.

**Recommended next actual engineering task:** prioritize **Gate A1-N2**, especially the Table 8 interpolation/source-image question and the exact 86-km tie-break. Numerical benchmarking a source-interpolation policy that has not been accepted risks measuring the wrong mathematical model with great precision.

## G. Evidence fingerprints (local package files)

These SHA-256 values identify the specific V3 reports on which the observed maxima above were calculated. They are not signatures of an authoritative scientific source.

```text
9b65edceb7681c7ab362a618b80945b7225802da0aca6b33e6e8f810edad98b7  accuracy_summary.csv
8a0753c9490bd404148c5aeb356b33fa94b4d3c26666bdb09c5c7f23c9552408  fma_pairwise.csv
c8e03a8031c2f10a157015a5723bc8726cc306e369e15c93b25cc7bf5146c8f3  boundary_continuity.csv
```

## H. Review/approval instruction

This document is intended for `docs/design/candidates/`, **not** `docs/design/BBTC_EXTERNAL_BALLISTICS_DESIGN_CONTRACT.md`. Review every normative-looking sentence against the original USSA76 publication and current BBTC API requirements before accepting it. Do not commit a claimed accepted limit merely because the observed test values lie below a proposed envelope.
