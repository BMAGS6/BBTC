# Drag-1a: reference-drag catalog and legacy-data audit

**Status:** Candidate implementation for review; not a scientific release.
**Baseline:** BBTC rewrite commit `9e3803e2bea52e730e492ce4c3ae296094ce272f`.
**Legacy source branch:** historic `main` (read only).
**Review date:** 2026-12-24.

## Purpose and scope

This checkpoint introduces ten named reference-model identities and an
allocation-free structural validation API for caller-owned numeric tables.
It does **not** import built-in drag datasets, evaluate `Cd(Mach)`, provide
ballistic coefficients, change EB3.5 provider contracts, or provide operational
trajectory corrections. All named built-in models remain unavailable and
scientifically unqualified. A successful metadata lookup means only that the
model identity is recognized.

The API keeps reference-model identity, candidate data availability, physical
quantity, and scientific qualification distinct; this distinction is essential
when revisiting archival sources or supporting user-provided tables.

## Audit inventory

The following inventory was obtained by independently scanning every numeric
line in the original `main:CSV_Files/*.csv` files. Minimum and maximum Mach are
**observations**, not accepted numerical domains. Each `blob SHA` identifies
exactly the original GitHub file audited (not the value of a computed checksum).

| Name | Lines | Observed Mach min | max | Ordered and unique? | Finite, positive ordinates? | Candidate source | Legacy Git blob SHA |
|---|---:|---:|---:|---|---|---|---|
| G1 | 79 | 0 | 5 | Yes | Yes | `mcg1.txt` | `039ca8eb5a5f0d6ab5c9f9a199f711dae68050d6` |
| G2 | 85 | 0 | 5 | Yes | Yes | `mcg2.txt` | `f81bc53e68d59f982b46d7257a552ccdba90aac1` |
| G5 | 76 | 0 | 5 | Yes | Yes | `mcg5.txt` | `3b22fcc5e90c5ee0796628ce8d5bcfcf42ed723b` |
| G6 | 79 | 0 | 5 | Yes | Yes | `mcg6.txt` | `d208948baed7d07595c56ecd59499dc99873b630` |
| G7 | 84 | 0 | 5 | Yes | Yes | `mcg7.txt` | `bfb7ef9b06026df34cb0cf501763b9c3eb6938a1` |
| G8 | 78 | 0 | 5 | Yes | Yes | `mcg8.txt` | `eaf72f1f87364308ab4a810f2428e67f9cc3dbe6` |
| GI | 81 | 0 | 5 | Yes | Yes | `mcgi.txt` | `b94bd2d21a61b6018d9033afc2afc620edd2d343` |
| GL | 33 | 0.355452 | 3.199067 | **No** | Yes | `olin.txt` | `fe79431d503bc857f90f02e6fc68d1f5ad04970a` |
| GS | 81 | 0 | 4 | Yes | Yes | `mcgs.txt` | `9a02fadd489e8b40abcb81a5b95049036b2b99bf` |
| RA4 | 87 | 0 | 4 | Yes | Yes | `ra4.txt` | `f8716043d5beb49e3d66aebde36c4741c7288ebc` |

**Source collection:** https://jbmballistics.com/downloads.html

That page identifies the eight G-reference Cd-versus-Mach tables and a
9/16-inch sphere as BRL-derived material and expressly notes uncertainty about
RA4's original origin. The page separately links *G-function* retardation
values for G1/G5/G6/GL from E. D. Lowry (Winchester-Western, 1965), not Cd.
This is provenance evidence, not itself a determination of primary-source
accuracy or open-source redistribution licensing. JBM describes its hosted
files as free for public use but does not supply a separate permissive software
license for every underlying table.

### Critical GL defect and semantic mismatch

Original `main:CSV_Files/GL.csv` is not a usable ordered function:

- Line 10: Mach `1.155219`, ordinate `0.1663`.
- Line 12: Mach `1.155219`, ordinate `0.2033`. This duplicates line 10
  with a different ordinate, after line 11 Mach `1.244082`.
- Line 31: Mach `3.199067`, followed by line 32 Mach `3.021341`.

The ordinate sequence follows the *GL* column of JBM's `olin.txt`, where
values are indexed by **velocity in feet per second** (400–3600 ft/s), not Mach;
for example, the 1300 and 1500 ft/s rows contain 0.1663 and 0.2033.
This strong correspondence indicates that a historical G-function was
relabelled as dimensionless `Cd` and converted to an approximate Mach grid in
the old BBTC dataset. The exact intended reference atmosphere and conversion
are not established. Do not correct the duplicated node by guessing its Mach
coordinate, sort-and-merge the table, or transform the ordinate into Cd.

**Disposition:** GL remains a recognized model identity; it has no admissible
built-in numeric dataset and must never be silently replaced with G1.

### Remaining unknowns (all ten)

- Whole-file numerical equality with independently retrieved primary tables,
  beyond row-count/endpoint and spot checks against JBM, is still outstanding.
- Original publication and reference-area conventions must be documented.
- Distinguish dimensionless `Cd` from historical `G(v)` and any BC- or
  atmosphere-dependent retardation normalization.
- Establish separately the right to redistribute each raw dataset.
- Qualify interpolation and source precision before enabling an evaluator.
- Do not treat sphere Cd as independent of Reynolds number outside the
  underlying measurements' assumptions.

## Drag-1a contract

Public header: `include/bbtc/external_ballistics/reference_drag_catalog.h`.

- `catalog_get(model, out_entry)` succeeds for exactly ten identities.
- Every v1 entry returns `built_in_available = false` and
  `qualification = BBTC_EB_REFERENCE_DRAG_UNQUALIFIED`.
- Unknown identities return `BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION`; there
  is no fallback model or implicit file lookup.
- Output is zeroed before validation, apart from an invalid null output.
- Metadata strings have static lifetime; entries are copied by value.
- `table_validate_*` is a **structural** validator on borrowed arrays. It
  never assumes that a numeric ordinate is Cd or that data may be used for
  real-world calculations. The caller is responsible for source attribution,
  ownership, physical meaning, and accurate allocation length.
- The native `float`, `double`, and `long double` validation paths remain
  independent, with explicit NaN-over-infinity error precedence and positive
  zero output on failure.
- No allocation, global mutable selection, external I/O, interpolation,
  extrapolation, or automatic coefficient-provider wrapping is introduced.
- No existing status numeric values or EB3.5 ABI contracts are changed.

## Acceptance requirements and gate to Drag-1b

1. Build and execute the newly added `bbtc.eb_reference_drag_catalog` test
   with GCC and Clang, Debug and Release, including null/unknown IDs, malformed
   arrays, duplicates, ordering, numeric domains, NaN/infinity, and native
   precision. Execute the existing full BBTC suites as regression checks.
2. Repeat the complete source-data audit reproducibly using
   `tools/drag/audit_legacy_reference_drag.py` against the exact historical
   commit, not a working tree with possible local changes.
3. Preserve GL as blocked; do not promote an inferred, repaired table.
4. Separately confirm a suitable physical convention, primary-source
   provenance, redistribution permission, and independent numerical oracle for
   each model before changing its qualification state or enabling runtime
   evaluation.
5. Future user-defined table APIs must require explicit physical meaning and
   cannot use the built-in `model` enum as a magic name for custom data.

**Important:** passing this checkpoint authorizes only the catalog and input
validation infrastructure, not ballistic numerical performance or scientific
accuracy claims.
