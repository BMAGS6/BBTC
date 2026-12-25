# Drag-1b0: independently retrieved reference-drag source comparison

**State:** candidate provenance verification tooling; not approved scientific data.
**Branch:** `feature/eb_drag_models_1b` based on Drag-1a commit `c826afe`.
**Legacy bytes:** pinned Git tree at `4c69399aa8c857f4865984cf83ba5fb62819cb2e`.

## Purpose

A structurally valid old CSV is not necessarily an accurate, correctly
identified physical reference curve. Drag-1a verified *what was stored* in the
historical BBTC repository. This sub-milestone compares it, row by row, to
independently retrieved source files from JBM Ballistics.

The comparison tool is intentionally read-only and offline. It accepts
**user-supplied byte-for-byte downloads**, so that a scientific reviewer may
archive, hash, inspect, and later reproduce exactly the same external material.
It **does not ship or regenerate drag data** and does not create a numerical
interpolation API. There is no trajectory or force calculation here.

## Candidate upstream material

JBM's [download index](https://jbmballistics.com/downloads.html) says the
G1/G2/G5/G6/G7/G8/GI CD-versus-Mach curves and the 9/16-inch sphere were
obtained from BRL; it separately cautions that the original source of RA4 is
uncertain. G1/G5/G6/GL velocity-based historical G-functions are listed
separately, attributed to E. D. Lowry's Winchester-Western/Olin publication
(1965). Those source categories **must not be conflated**.

| Historical BBTC identity | Candidate JBM file | Compared quantities |
|---|---|---|
| G1 | `mcg1.txt` | Mach, Cd |
| G2 | `mcg2.txt` | Mach, Cd |
| G5 | `mcg5.txt` | Mach, Cd |
| G6 | `mcg6.txt` | Mach, Cd |
| G7 | `mcg7.txt` | Mach, Cd |
| G8 | `mcg8.txt` | Mach, Cd |
| GI | `mcgi.txt` | Mach, Cd |
| GS | `mcgs.txt` | Mach, Cd, 9/16-inch sphere |
| RA4 | `ra4.txt` | Mach, Cd; underlying source uncertain |
| GL | `olin.txt` | GL **ordinates only**; source axis is ft/s |

The source URLs are `https://jbmballistics.com/downloads/<file>`.

## Acquisition (one-time outside BBTC's build)

From the existing `BBTC_VVUQ_B2b` worktree, save upstream material **outside**
the repository. These downloads are evidence, not version-controlled source.

```bash
(
    set -e

    ROOT="$HOME/BBTC_Research/Drag_1b"
    mkdir -p "$ROOT/upstream"

    for file in mcg1 mcg2 mcg5 mcg6 mcg7 mcg8 mcgi mcgs ra4 olin; do
        curl --fail --location --silent --show-error \
            "https://jbmballistics.com/downloads/${file}.txt" \
            --output "$ROOT/upstream/${file}.txt"
    done

    sha256sum "$ROOT"/upstream/*.txt > "$ROOT/upstream_sha256.txt"

    cd "$HOME/Projects/BBTC_VVUQ_B2b"
    python3 -m unittest discover -s tests \
        -p test_drag_reference_source_comparison.py -v

    python3 tools/drag/compare_reference_drag_sources.py \
        --upstream-dir "$ROOT/upstream" \
        > "$ROOT/source_comparison.json"
)
```

Exit code 0 means that **the nine Cd/Mach candidate source sequences match the
pinned historical data numerically, row for row**. It does **not** certify
their original experiments, licensing, projectile geometry, reference area,
interpolation accuracy, BC conventions, or suitability in a simulation.

Exit code 1 means some evidence could not be parsed or authenticated; exit code
2 means at least one Cd/Mach numeric comparison differs (the JSON report is
still emitted). In either case review the report and source bytes; never
"repair" the historical data just to get a green result.

### GL special handling

The historical BBTC `GL.csv` contains a duplicate Mach coordinate with
inconsistent ordinates and two ordering inversions, and is **not valid for
interpolation**. The Olin GL column, by contrast, is tabulated against
velocity in feet per second. A row-by-row match between the *ordinates* can
help identify where the old values came from; it cannot prove a valid mapping
of ft/s to Mach, cannot certify a reference atmosphere, and emphatically
cannot convert a G-function into a dimensionless Cd curve.

The comparator deliberately labels GL as **blocked in all cases**, including
if all of its numeric ordinates match the candidate Olin column.

### Observed provenance outcome: three positional disagreements in GL

The independently saved JBM `olin.txt` and the original, pinned BBTC
`CSV_Files/GL.csv` each have **33 GL ordinates**. The Drag-1b0 comparator
reported **three same-position ordinate mismatches**, all in rows 31–33
(one-based data row numbers):

| Data row | Legacy BBTC (nominal Mach, G ordinate) | JBM Olin (ft/s, GL ordinate) |
|---:|---|---|
| 31 | `(3.199067, 0.6090)` | `(3400, 0.5716)` |
| 32 | `(3.021341, 0.5716)` | `(3500, 0.5907)` |
| 33 | `(3.110204, 0.5907)` | `(3600, 0.6090)` |

The final three ordinate values are a **cyclic permutation**, not three
new numerical values: BBTC has `0.6090, 0.5716, 0.5907`, while Olin lists
`0.5716, 0.5907, 0.6090`. The remaining 30 ordered ordinates agree, and
all 33 ordinate values agree as a multiset. **Neither a matching multiset
nor a hypothetical row reordering is sufficient to define a usable
interpolation function.** The comparator correctly reports a failed ordered
GL match while allowing the nine separately compared Cd/Mach tables to pass.

A separate historical defect remains at legacy rows 10 and 12: the nominal
Mach value `1.155219` occurs twice, with conflicting ordinate values
`0.1663` and `0.2033`. Olin associates those ordinates with 1300 ft/s and
1500 ft/s, respectively. The archived legacy axes have no independently
verified conversion assumptions. These defects are **independent of the
three tail-row positional disagreements**. Do not invent a corrected Mach
value, rearrange the records in production, or interpret this G-function as
`Cd(Mach)`.

**Acceptance disposition:** historical provenance relationship strengthened;
GL structural validation remains failed, physical quantity remains
`HISTORICAL_G`, and built-in availability and scientific qualification
remain closed. Raw original bytes, the upstream source SHA-256 hashes, and
the comparator JSON belong in the external Drag-1b research evidence archive.

## Scientific release gates remaining after comparison

Before any compiled-in reference table becomes available:

1. Independently verify original definitions of Cd, projectile reference
   diameter and area, test/reduction methods, and any atmospheric assumptions.
2. Resolve whether downstream standard BCs are compatible with the chosen
   reference model. Do not assume all BC or G-function conventions are equal.
3. Establish redistributability under the intended BBTC license, separately
   from the site's informal statement that files are free for public use.
4. Decide and test interpolation and endpoint policy; explicitly reject
   out-of-domain requests instead of clamping or extrapolating silently.
5. Record source bytes and hashes in the external evidence directory, and
   document numerical discrepancies without destroying the original evidence.
6. Add native `float`, `double`, and `long double` tests and end-to-end
   qualification before changing `built_in_available` or `qualification`.

Passing this milestone authorizes only **evidence-supported next steps**, not
auto-enabling a named model. Keep the Drag-1a catalog flags unchanged.
