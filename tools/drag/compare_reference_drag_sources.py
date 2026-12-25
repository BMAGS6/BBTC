#!/usr/bin/env python3
"""Compare pinned BBTC drag files with independently saved JBM source files.

This is a read-only, evidence-producing utility for Drag-1b0. It is deliberately
*not* a data importer, coefficient generator, licensing determination, or drag
model selector. The program makes no HTTP requests: callers independently
retrieve and preserve the source bytes being compared.

Example (from any BBTC worktree containing the pinned original history)::

    python3 tools/drag/compare_reference_drag_sources.py \
        --upstream-dir "$HOME/BBTC_Research/Drag_1b/upstream" \
        > "$HOME/BBTC_Research/Drag_1b/source_comparison.json"

Exit status:
    0  The seven named G-series Cd/Mach tables, the sphere table, and RA4
       match their proposed JBM sources numerically, row for row. GL is still
       UNQUALIFIED even if its ordinate sequence matches Olin.
    1  The evidence could not be examined reliably (missing file, malformed
       source, missing Git history, or incorrect legacy Git blob identity).
    2  At least one Cd/Mach source comparison disagrees numerically. A JSON
       report is still emitted so differences can be reviewed and preserved.

Even a zero exit status is NOT evidence of independent primary-source accuracy,
valid physical normalization, ownership/licensing, or suitability for runtime
trajectories. It proves only the stated comparison with the retrieved files.
"""

from __future__ import annotations

import argparse
from decimal import Decimal, InvalidOperation
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
from typing import Any

# Import the Drag-1a baseline; do not maintain a second independently editable
# list of legacy Git blob digests or silently drift to the mutable main branch.
from audit_legacy_reference_drag import EXPECTED, LEGACY_REF, audit


# The proposed source file names correspond to the links in JBM's archive.
# This mapping is an audit lead, NOT a claim that licensing or origin has been
# independently established for all the listed measurements.
CD_SOURCES: dict[str, str] = {
    "G1": "mcg1.txt",
    "G2": "mcg2.txt",
    "G5": "mcg5.txt",
    "G6": "mcg6.txt",
    "G7": "mcg7.txt",
    "G8": "mcg8.txt",
    "GI": "mcgi.txt",
    "GS": "mcgs.txt",
    "RA4": "ra4.txt",
}
GL_SOURCE = "olin.txt"
UPSTREAM_PAGE = "https://jbmballistics.com/downloads.html"


class EvidenceError(ValueError):
    """The supplied evidence cannot be interpreted without inventing facts."""


def decimal_number(text: str, context: str) -> Decimal:
    """Parse one *finite* source value exactly as its decimal text specifies.

    Using ``Decimal`` avoids introducing binary floating-point rounding into
    the provenance comparison; a comparison of ``0.10`` and ``0.100`` therefore
    succeeds, while a numerical alteration of one final digit does not.
    """
    try:
        value = Decimal(text)
    except InvalidOperation as exc:
        raise EvidenceError(f"{context}: invalid decimal {text!r}") from exc
    if not value.is_finite():
        raise EvidenceError(f"{context}: nonfinite decimal {text!r}")
    return value


def parse_cd_mach(content: bytes, label: str) -> list[tuple[Decimal, Decimal]]:
    """Read a two-column Cd/Mach file, accepting commas or ASCII whitespace.

    JBM's archived files use both comma-separated (e.g. RA4) and tab-separated
    (e.g. G1) layouts. We permit formatting differences, but never silently
    discard nonempty lines, merge Mach values, sort, extrapolate, or assume a
    missing coefficient. Values are validated structurally, not physically.
    """
    try:
        lines = content.decode("utf-8-sig").splitlines()
    except UnicodeDecodeError as exc:
        raise EvidenceError(f"{label}: input is not UTF-8 text") from exc

    result: list[tuple[Decimal, Decimal]] = []
    for line_number, raw in enumerate(lines, 1):
        stripped = raw.strip()
        if not stripped:
            continue
        tokens = re.split(r"[,\s]+", stripped)
        if len(tokens) != 2:
            raise EvidenceError(
                f"{label}:{line_number}: expected two numeric fields, got {tokens!r}"
            )
        mach = decimal_number(tokens[0], f"{label}:{line_number}:Mach")
        ordinate = decimal_number(tokens[1], f"{label}:{line_number}:Cd")
        if mach < 0 or ordinate <= 0:
            raise EvidenceError(f"{label}:{line_number}: invalid coefficient domain")
        if result and mach <= result[-1][0]:
            raise EvidenceError(f"{label}:{line_number}: Mach is not strictly increasing")
        result.append((mach, ordinate))
    if len(result) < 2:
        raise EvidenceError(f"{label}: fewer than two valid rows")
    return result


def parse_olin_gl(content: bytes) -> list[tuple[Decimal, Decimal]]:
    """Extract only the GL column of the velocity-indexed Olin G-function.

    The archival table begins with ``V G1 G5 G6 GL``. ``V`` is an integer
    velocity in feet per second; GL is NOT a Mach-indexed Cd ordinate. Some G1
    cells contain editorial asterisks, and velocities beyond the GL range
    include ``**`` or omitted GL values. Those other columns are immaterial.
    We never reinterpret velocity as Mach or convert a G-function into Cd.
    """
    try:
        lines = content.decode("utf-8-sig").splitlines()
    except UnicodeDecodeError as exc:
        raise EvidenceError("olin.txt: input is not UTF-8 text") from exc

    if not lines or lines[0].split() != ["V", "G1", "G5", "G6", "GL"]:
        raise EvidenceError("olin.txt: missing expected V/G1/G5/G6/GL header")

    result: list[tuple[Decimal, Decimal]] = []
    for line_number, raw in enumerate(lines[1:], 2):
        parts = raw.split()
        if not parts:
            continue
        # Ignore free-text editorial footnotes, but do not ignore a partially
        # formed numeric row: it could hide a missing or corrupted GL value.
        if not parts[0].isdigit():
            continue
        velocity = decimal_number(parts[0], f"olin.txt:{line_number}:V")
        if velocity <= 0:
            raise EvidenceError(f"olin.txt:{line_number}: nonpositive velocity")
        if result and velocity <= result[-1][0]:
            raise EvidenceError(f"olin.txt:{line_number}: velocity not increasing")
        if len(parts) < 5 or parts[4] == "**":
            # End of the historical GL column's published valid range; do not
            # fill the blank range or extrapolate it.
            continue
        if len(parts) != 5:
            raise EvidenceError(f"olin.txt:{line_number}: unexpected column count")
        gl = decimal_number(parts[4], f"olin.txt:{line_number}:GL")
        if gl <= 0:
            raise EvidenceError(f"olin.txt:{line_number}: nonpositive G-function")
        result.append((velocity, gl))
    if len(result) < 2:
        raise EvidenceError("olin.txt: missing or incomplete GL sequence")
    return result


def compare_cd_rows(
    model: str,
    legacy: list[tuple[Decimal, Decimal]],
    upstream: list[tuple[Decimal, Decimal]],
) -> dict[str, Any]:
    """Compare complete numerical row sequences without resampling or repair."""
    differences = []
    for i, (old, source) in enumerate(zip(legacy, upstream), start=1):
        if old != source:
            differences.append({
                "row": i,
                "legacy": [str(v) for v in old],
                "upstream": [str(v) for v in source],
                "mach_equal": old[0] == source[0],
                "cd_equal": old[1] == source[1],
            })
    row_counts_equal = len(legacy) == len(upstream)
    return {
        "model": model,
        "comparison_type": "same-order Cd/Mach numeric identity",
        "legacy_rows": len(legacy),
        "upstream_rows": len(upstream),
        "row_counts_equal": row_counts_equal,
        "mismatch_count_in_shared_rows": len(differences),
        "first_mismatches": differences[:12],
        "numeric_match": row_counts_equal and not differences,
        "source_physically_qualified": False,
        "runtime_enabled": False,
    }


def compare_gl_ordinates(
    legacy: list[tuple[Decimal, Decimal]],
    olin: list[tuple[Decimal, Decimal]],
) -> dict[str, Any]:
    """Compare *only* G-function ordinates; velocity and Mach cannot be paired.

    We intentionally do not claim that any legacy Mach values correspond to
    the velocities of Olin's GL column. Preserving the original record order
    reveals a probable transcription relationship without authorizing the
    malformed legacy table for numerical use.
    """
    differences = [
        {"row": i, "legacy_ordinate": str(old[1]),
         "olin_gl_ordinate": str(source[1])}
        for i, (old, source) in enumerate(zip(legacy, olin), 1)
        if old[1] != source[1]
    ]
    return {
        "model": "GL",
        "comparison_type": "ordered ordinates only; axes have DIFFERENT units",
        "legacy_axis": "unverified legacy Mach coordinate",
        "upstream_axis": "velocity (ft/s)",
        "legacy_rows": len(legacy),
        "upstream_rows": len(olin),
        "row_counts_equal": len(legacy) == len(olin),
        "ordinate_mismatch_count_in_shared_rows": len(differences),
        "first_mismatches": differences[:12],
        "ordinate_sequence_match": len(legacy) == len(olin) and not differences,
        "source_physically_qualified": False,
        "runtime_enabled": False,
        "disposition": "BLOCKED: invalid legacy ordering and G-function/Cd mismatch",
    }


def legacy_bytes_at_ref(model: str, legacy_ref: str) -> bytes:
    """Read one file through Git; never depend on whichever branch is active."""
    try:
        return subprocess.check_output(
            ["git", "show", f"{legacy_ref}:CSV_Files/{model}.csv"],
            stderr=subprocess.PIPE,
        )
    except (OSError, subprocess.CalledProcessError) as exc:
        raise EvidenceError(f"cannot read pinned legacy Git file {model}: {exc}") from exc


def collect(upstream_dir: Path, legacy_ref: str) -> dict[str, Any]:
    """Build a deterministic audit report with hashes for both source families."""
    source_cache: dict[str, bytes] = {}
    filenames = [*CD_SOURCES.values(), GL_SOURCE]
    for filename in filenames:
        try:
            data = (upstream_dir / filename).read_bytes()
        except OSError as exc:
            raise EvidenceError(f"cannot read upstream evidence {filename}: {exc}") from exc
        if not data:
            raise EvidenceError(f"upstream evidence {filename} is empty")
        source_cache[filename] = data

    records: list[dict[str, Any]] = []
    for model in EXPECTED:
        raw = legacy_bytes_at_ref(model, legacy_ref)
        baseline = audit(model, raw)
        if (not baseline["blob_matches_baseline"]
                or baseline["record_count"] != EXPECTED[model][0]):
            raise EvidenceError(
                f"pinned legacy {model} is not the Drag-1a audited Git blob"
            )
        # GL cannot pass strict structural validation by design, so parse the
        # original numeric sequence without claiming it is a usable table.
        legacy = parse_raw_legacy_csv(raw, model)
        if model == "GL":
            filename = GL_SOURCE
            upstream = parse_olin_gl(source_cache[filename])
            comparison = compare_gl_ordinates(legacy, upstream)
        else:
            filename = CD_SOURCES[model]
            upstream = parse_cd_mach(source_cache[filename], filename)
            comparison = compare_cd_rows(model, legacy, upstream)
        comparison.update({
            "upstream_url": f"https://jbmballistics.com/downloads/{filename}",
            "upstream_sha256": hashlib.sha256(source_cache[filename]).hexdigest(),
            "legacy_git_blob_sha1": baseline["blob_sha"],
            "legacy_structurally_valid": baseline["structurally_valid"],
        })
        records.append(comparison)

    cd_matches = all(r["numeric_match"] for r in records if r["model"] != "GL")
    return {
        "audit": "Drag-1b0 candidate provenance comparison",
        "legacy_ref": legacy_ref,
        "upstream_index": UPSTREAM_PAGE,
        "upstream_retrieval": "local user-supplied byte copies; not downloaded by this tool",
        "all_cd_numeric_sequences_match_candidates": cd_matches,
        "any_source_scientifically_qualified": False,
        "any_builtin_runtime_enabled": False,
        "gl_remains_blocked": True,
        "results": records,
    }


def parse_raw_legacy_csv(content: bytes, label: str) -> list[tuple[Decimal, Decimal]]:
    """Preserve the malformed legacy row sequence (especially GL) verbatim.

    Unlike :func:`parse_cd_mach`, this routine imposes no monotonic-Mach
    constraint because the historical GL file contains known inversions.
    The exact Git blob SHA is independently verified before this routine is
    called, so this function only needs to parse its two decimal columns.
    """
    try:
        lines = content.decode("utf-8").splitlines()
    except UnicodeDecodeError as exc:
        raise EvidenceError(f"legacy {label}: input is not UTF-8") from exc
    result = []
    for i, raw in enumerate(lines, 1):
        if not raw.strip():
            continue
        parts = raw.split(",")
        if len(parts) != 2:
            raise EvidenceError(f"legacy {label}:{i}: malformed CSV")
        result.append((
            decimal_number(parts[0].strip(), f"legacy {label}:{i}:Mach"),
            decimal_number(parts[1].strip(), f"legacy {label}:{i}:ordinate"),
        ))
    return result


def main() -> int:
    """Compare local evidence and return an exit code aligned with its limits."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upstream-dir", type=Path, required=True,
                        help="Directory with the exact JBM .txt downloads")
    parser.add_argument("--legacy-ref", default=LEGACY_REF,
                        help="Pinned legacy commit (default: Drag-1a baseline)")
    args = parser.parse_args()

    try:
        report = collect(args.upstream_dir, args.legacy_ref)
    except EvidenceError as exc:
        print(f"source comparison error: {exc}", file=sys.stderr)
        return 1
    json.dump(report, sys.stdout, indent=2, ensure_ascii=True)
    sys.stdout.write("\n")
    if not report["all_cd_numeric_sequences_match_candidates"]:
        print("Cd/Mach source mismatches: review JSON before any qualification", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
