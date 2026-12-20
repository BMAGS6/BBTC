# BBTC EB5.2 — A1-N3 transactional native threshold lifecycle (Research V1)

> **UNACCEPTED RESEARCH EXPERIMENT.** Does not modify sealed EB5.1, accepted
> A1-N2D D01–D09, the original V3 evaluator or the authoritative BBTC design
> contract. Expected branch ancestor: `d92b1e018601b784701bff4da2a5934603f88816`.

## The engineering question

The preceding A1-N3 benchmark showed that **six preverified native threshold
comparisons** are much faster than repeatedly decomposing binary significands
and performing bounded multiword integer arithmetic. It did *not* establish
how production code should initialize or own such thresholds. This experiment
specifies and tests one possible **per-instance, no-global-cache** lifecycle:

1. A caller owns a type-specific table (`float`, `double`, `long double`).
2. On initialization, clear the output table immediately. Reject unsupported
   radix, significand sizes, or rounding mode explicitly.
3. Build all six thresholds in a separate local table using the **unchanged
   committed** exact integer classifier. For each, check the cutoff itself is
   at/above the exact rational layer transition and its immediate predecessor
   is below it. Verify ascending ordering.
4. **Commit** the table only after every boundary passes; record `ready` last
   in the local table and copy the complete object. A fault, including a
   mid-construction injected failure, leaves the caller's output fully zero.
5. Classify only finite geometric `0 <= z <= 86'000 m`. Reject invalid
   input, uninitialized tables, wrong rounding mode, and null pointers.
   Establish zero integer output for every failure if a result pointer exists.
6. After initialization, the read-only table contains precisely six native
   thresholds plus a readiness marker. No mutable process-global state,
   heap allocation, or cross-family floating-point demotion is needed.

These statuses and structs are **test-local**, not public BBTC ABI promises.
Some assumptions may need revision during eventual EB5.2 integration.

## Source and layout

- `threshold_lifecycle.c` — C23 research harness with exact comparator
  inclusion from the prior A1-N3 reference package. The reference file is
  included unchanged with only its standalone `main` renamed; this is not a
  recommended production translation-unit architecture.
- `verify_lifecycle.py` — compile and run GCC/Clang `-O0`, `-O2`, ASan and
  UBSan. Read `%a`/`%La` as exact Python `Fraction` values and check the
  published reference source's SHA-256 before execution. No use of Python
  binary64 floats to represent a native `long double` altitude.
- `SHA256SUMS` — document and test-source integrity (not a signature).

`threshold_lifecycle.c` deliberately includes a fault-injection argument in
its **internal** initializer. Tests check failure after each of six cutoffs
in all three native families; real production code should not expose this
parameter. It also checks 30 threshold-adjacent input cases per family,
2,048 additional deterministic cases per family, domain and nonfinite inputs,
signed zero, null and uninitialized states, and **four concurrent read-only
threads per native type** with a shared immutable table. Tests reject wrong
rounding mode both during initialization and evaluation, and reject
`-ffast-math` builds.

The program requires a build environment supporting C23, pthreads, the exact
reference's `frexp*`, `nextafter*` and `%a`/`%La`, and the FE_TONEAREST and
FE_UPWARD modes. The harness is POSIX-oriented; this does not certify Windows
or any non-native `long double` representation.

## Run (inside the sibling research directory)

```bash
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 verify_lifecycle.py
```

The runner builds only within a Python temporary directory and does not
modify any BBTC file or write generated benchmark artifacts into the repo.
All output is to the terminal. It fails if the exact reference's checksum
is different from the published checkpoint.

## Expected evidence and non-claims

The first trial machine has `FLT_RADIX=2`, mantissa bits 24/53/64 and storage
4/8/16 bytes. GCC/Clang `-O0/-O2` must each generate 18 thresholds agreeing
with exact rational mathematics, then exercise transactional initialization,
read-only reuse, and rejection semantics. ASan/UBSan runs are additional
checks; passing does not prove data-race freedom or total correctness.

**Not yet qualified:** binary128 `long double`, binary64 alias `long double`,
Windows/MSVC, 32-bit ABIs, other libc/libm implementations, extended rounding
profiles, fast-math, virtual-machine or cross-ABI calling conventions, full
thermodynamic accuracy, or every concurrently possible API use. Also,
`FE_TONEAREST` checks must later be reconciled with actual compiler fenv
semantics and with the rest of the evaluator; the selected policy may be
stricter than mathematically required for exact layer comparison alone.

## Design recommendation after this gate

Prefer a **caller-owned, read-only-after-initialization** threshold table
constructed using the exact comparator or a verified format-specific table.
Before making this a public commitment, specify lifecycle and failure rules,
per-target support, whether tables are created per context or preconstructed
as immutable compile-time data, and whether state can safely be copied or
shared. Verify the policy on additional real ABIs before A1-N3 acceptance;
then run A1-N4 independent holdouts of complete atmospheric outputs.

This package cannot be used as an acceptance claim for any numerical tolerance.
