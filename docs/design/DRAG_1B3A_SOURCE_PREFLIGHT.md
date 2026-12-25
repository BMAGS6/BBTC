# Drag-1b3a — Offline reference-source evidence preflight

**Status:** developer-only provenance preflight; **not** a runtime model integration.

**Base checkpoint:** `b37ebda` on `feature/eb_drag_models_1b`.

**Production code changed:** none. No alterations to `bbtc::bbtc`, the public
reference catalog, G-function physics, interpolation arithmetic, or trajectory
integration. **All ten named built-ins remain unqualified and unavailable.**

## 1. Motivation and strict scope

Drag-1b0 established that nine candidate Cd/Mach numeric sequences match
independently saved JBM source files and that GL cannot be interpreted as
another Cd/Mach sequence. Drag-1b2a/b0 established a reusable exact-rational
measurement tool and a better understanding of cancellation sensitivity in
our native-precision interpolator.

These separate results are useful, but an external report is not a controlled
runtime data dependency. An unchanged report can outlive a changed local file;
a typo or omission in a candidate roster can escape a superficial inspection.

**Drag-1b3a checks that the evidence we already gathered is still internally
consistent.** It is deliberately the *smallest next step* before any later
reference-data packaging discussion, rather than another interpolation research
project. It does **not** build a coefficient table or authorize one for use.

## 2. New offline tool

`tools/drag/check_reference_source_preflight.py` accepts two existing inputs:

1. The JSON report produced by the pinned Drag-1b0 source comparator.
2. The directory containing the ten source files that comparator examined.

It emits a deterministic JSON **review manifest** with per-model status,
observed SHA-256, source filename, parsed row count, known Git-blob identity,
quantity category, and reasons for any evidence inconsistency.

The new tool imports the original source filename mapping, pinned legacy
commit/identities, and strict numeric parsers from
`compare_reference_drag_sources.py`. It does **not** create an independent
editable roster that can drift away from Drag-1b0.

### Required evidence checks

- Exactly ten distinct recognized model identities; no missing/extra IDs.
- The report's legacy revision is the pinned Drag-1a Git revision, not the
  mutable active branch or modern `main`.
- Nine Cd/Mach sequences explicitly match their audited historical records,
  with equal row counts, zero mismatches, and valid legacy structure.
- The SHA-256 of each current upstream file agrees with the prior report.
- All ten upstream files re-parse under the *correct* source format and axis
  semantics; rows remain in source order and are not silently repaired.
- Each row count and Git-blob identity agrees with the pinned Drag-1a registry.
- The global comparison record never claims production enablement or scientific
  qualification, even if every numerical row matches.
- GL retains its separate historical `G(v)` classification, velocity-in-ft/s
  upstream axis, malformed legacy structure, and explicit `BLOCKED` disposition.

**Deliberately not checked:** whether original experiments were physically
correct; coefficient reference area/diameter; actual instrument uncertainty;
BC conventions; interpolation approximation to measured physical curves;
licensing or legal rights to redistribute datasets; suitability in any
external-ballistics simulation. Those require separate evidence and review.

## 3. Output and fail-closed interpretation

A consistent report returns exit code **0** and
`"result": "EVIDENCE_CONSISTENT_NOT_QUALIFIED"`.

A mismatch returns exit code **1** and `"result": "BLOCKED"`, with `issues`
for each affected candidate, plus `global_issues` when relevant. The manifest
is still written for review; no data is silently corrected.

Malformed JSON, a missing model identity, duplicate identity, unreadable JSON,
or unwritable report destination returns exit code **2**. A missing individual
upstream file instead produces a fail-closed BLOCKED manifest (exit code 1).

**A preflight pass is not a release gate.** The output always reports:

```json
{
  "all_redistribution_rights_reviewed": false,
  "any_production_enabled": false,
  "any_scientifically_qualified": false,
  "reference_data_embedded": false
}
```

Each individual model similarly has `redistribution_rights: UNREVIEWED`,
`physical_normalization: UNREVIEWED`, and `production_enabled: false`.
Those values are intentionally not derived from SHA-256 matches or supplied
source metadata. No command-line switch turns them on.

### Expected disposition after a successful run

The nine Cd/Mach *candidate sequences* remain eligible for further scientific
and licensing review, not live use. GL continues to be tracked as a historical
velocity-indexed G-function requiring its own convention, unit, and provenance
assessment. This is the same decision reached in Drag-1b0, expressed as a
machine-checkable handoff record.

## 4. Reproduction on the developer's machine

Prerequisites: Python 3.9+, the original Drag-1b0 comparison file, and the
saved JBM evidence bytes in the user's external research directory. The tool
requires no compiler, CMake reconfiguration, Python packages, or network.

```bash
(
    set -e
    cd "$HOME/Projects/BBTC_VVUQ_B2b"

    ROOT="$HOME/BBTC_Research/Drag_1b"
    mkdir -p "$ROOT/Drag_1b3a"

    python3 -m unittest discover -s tests \
        -p 'test_reference_source_preflight.py' -v

    python3 tools/drag/check_reference_source_preflight.py \
        --comparison "$ROOT/source_comparison.json" \
        --upstream-dir "$ROOT/upstream" \
        --output "$ROOT/Drag_1b3a/reference_preflight.json" \
        > "$ROOT/Drag_1b3a/preflight_stdout.json"
)
```

The two JSON copies should be byte-identical. To inspect the compact result:

```bash
python3 -c '
import json
from pathlib import Path
p = Path.home() / "BBTC_Research/Drag_1b/Drag_1b3a/reference_preflight.json"
r = json.loads(p.read_text(encoding="utf-8"))
print(r["result"])
for item in r["models"]:
    print(item["model"], item["quantity"], item["evidence_consistent"],
          item["parsed_row_count"], item["issues"])
'
```

If the original upstream files or comparison report have been intentionally
replaced, re-run Drag-1b0 against the *same pinned legacy Git revision* first,
and keep both versions of the audit outputs. Do not overwrite or repair evidence
simply to obtain a green status.

## 5. Regression and review policy

`tests/test_reference_source_preflight.py` creates synthetic input sequences
matching only the *shapes/counts* of the source files, never actual real-world
drag coefficients. It verifies a passing case and failure on changed source
bytes, malformed curves, missing files, source mismatches, mistaken GL Cd
classification, global release-gate changes, incorrect legacy revision,
duplicate/missing/unknown model IDs, and legacy Git digest mismatch.

The tests must run independently of the network, original pinned Git history,
and compiler-dependent floating-point formats. For repeatability, evidence
and expected outcomes are calculated with the Python standard library only.

## 6. Next roadmap boundary

Once this patch passes locally and is committed, further work should focus on
reviewing dataset licensing and original physical definitions, then designing
a separate **explicitly qualified** runtime data contract. Do not wire source
files into the existing catalog or change `built_in_available`/`qualification`
on the strength of checksum or interpolation accuracy alone.

The project should spend its development budget on dependable, purposeful
engineering milestones rather than exploring new interpolation schemes without
evidence of a practical need.
