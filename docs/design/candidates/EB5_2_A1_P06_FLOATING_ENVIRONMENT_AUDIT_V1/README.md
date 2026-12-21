# BBTC EB5.2 — P06 Bounded Compiler/Floating-Point Environment Audit V1

> **RESEARCH AUDIT ONLY. NOT AN ACCEPTED PRODUCTION BUILD CONTRACT OR
> FULL IMPLEMENTATION OF POLICY P06.** No modification to research V3,
> accepted D01–D09/P01–P10, existing BBTC APIs, or sealed EB5.1.
>
> Baseline: `4f1dc3c82bd6e5def8f453bee87eed15f926ad3d`,
> `rewrite/eb5_2_standalone_atmosphere_contract_v1`.

## 1. Why this narrowly scoped test exists

Accepted P06 requires `FE_TONEAREST` at initialization **and** evaluation,
rejection of unsafe optimizations, and a documented compiler/fenv contract.
Existing V3 research checks the rounding mode once in `evaluator_driver.c`
`main`, while the V3 evaluation functions themselves do **not** check it.
This separation is acceptable for a controlled research driver but **not**
sufficient to claim a guarded production API.

Our existing native ABI, threshold lifecycle and sanitizer studies passed.
This is **one** additional compiler/fenv investigation, not another numerical
algorithm contest or random-altitude search. It does not reopen A1-N4 research.

## 2. Compiler documentation relevant to the audit

- GCC documents that `#pragma STDC FENV_ACCESS` is **not implemented**, and
  that default fenv assumptions and `-frounding-math` matter. The exact
  dynamic-fenv optimizer behavior must be tested under a known toolchain:
  <https://gcc.gnu.org/onlinedocs/gcc/Floating-point-implementation.html>.
- Clang documents `-ffp-model=strict` and its `FENV_ACCESS ON` semantics,
  distinct from a non-strict/default compilation:
  <https://releases.llvm.org/23.1.0/tools/clang/docs/UsersManual.html>.
- GCC discusses `-fexcess-precision=standard` and C-specific rounding of
  intermediate results:
  <https://gcc.gnu.org/onlinedocs/gcc/Optimize-Options.html>.

These documents motivate specific tests. Passing them on a sample does **not**
replace their implementation caveats or establish whole-program correctness.

## 3. What the scripts actually check

1. Fingerprint **all unchanged V3 files** against the original manifest and
   pin the five specific C files used by the evaluator. Verify the published
   89-input convergence catalog and its underlying independent oracle.
2. Under GCC and Clang, each at `-O0` and `-O2`, compile the standalone
   `fenv_probe.c` with **explicit compiler-specific strict flags**:
   - GCC: `-frounding-math -ftrapping-math -fexcess-precision=standard`.
   - Clang: `-ffp-model=strict` (plus Clang's supported `FENV_ACCESS` pragma
     in the probe translation unit).
   - Both: `-std=c23 -fno-fast-math -ffp-contract=off`, strict warnings.
3. Exercise all four rounding modes with halfway ULP inputs for native
   `float`, `double`, x87-style `long double`, and verify actual results.
   Restore the initial rounding mode on completion. Abort on an unsupported
   mode or non-native ABI.
4. Compile the **unchanged** V3 `threshold_fma` research evaluator under
   both its original baseline flags and the compiler's strict audit flags.
   Run the existing V3 `--selftest` and exact ABI profile for each executable.
5. Evaluate the **same immutable 89 exact-native inputs** under `FE_TONEAREST`.
   Report how many strict and baseline outputs differ, and independently
   screen the strict results against the 220-digit nominal A1 reference.
   These ceilings are diagnostic only, **not accepted numerical tolerances**.
6. Preserve all log output outside Git. Temporary binaries are automatically
   deleted; no C evaluator, old report or test file is rewritten.

A difference between strict and baseline numerical outputs triggers a
`REVIEW:` line and must be evaluated at A1-N5. It is **not** silently
converted into a pass for production. The audit itself passes when its
invariants, probes and provisional numeric screens hold.

## 4. Run from the BBTC repository root

```sh
PKG=docs/design/candidates/EB5_2_A1_P06_FLOATING_ENVIRONMENT_AUDIT_V1
(
    cd "$PKG" || exit 1
    sha256sum --check SHA256SUMS
    PYTHONDONTWRITEBYTECODE=1 python3 test_fenv_audit.py
)
(
    cd "$PKG" || exit 1
    PYTHONDONTWRITEBYTECODE=1 python3 run_fenv_audit.py
)
```

Requires a current C23-capable GCC and Clang, Python 3.11+, a compatible
Linux x86-64 libc/libm, and default binary32/binary64/x87 extended formats.
Strict profile flags are *experimental candidates*, not newly approved
BBTC build requirements. Do not enable `-ffast-math` or silently substitute
an unqualified alternate `long double` ABI.

## 5. Interpretation and explicit stopping rule

**A passing P06 audit means:** On this exact compiler/runtime combination,
strict-profile test code followed the selected dynamic rounding modes,
and V3 outputs passed diagnostic screens for a fixed set of 89 inputs.
It does not prove dynamic-mode correctness for every C library routine,
full optimizer compliance, numerical global bounds or thread-wide fenv
behavior. It does not modify the original V3 evaluator's per-call policy.

**Outstanding A1-N5/P06 integration decisions:**

- Final build flags and their C runtime/ABI support matrix.
- Production **per-evaluation** `FE_TONEAREST` checks (plus init checks) and
  deterministically zeroed failure results, with BBTC public statuses.
- Documented policy forbidding changes to fenv during the evaluation;
  reconcile thread ownership/behavior and any compiler-specific caveats.
- If strict flags produce differing numerical outputs, qualify the selected
  build profile explicitly, without extrapolating old baseline maxima.

**Stop** after this one bounded audit unless it identifies a reproduced
correctness defect. Then prepare the A1-N5 engineering decision draft; do
not create yet another atmospheric numerical candidate merely to shave ULPs.
