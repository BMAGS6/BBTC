#!/usr/bin/env python3
"""Drag-1b3a: fail-closed preflight of reference-data *evidence*, not drag laws.

The pinned legacy/source comparator is the authority for numeric-sequence
identity. This script does not recalculate, correct, interpolate, embed, or
redistribute any of the source curves. Instead it cross-checks its saved JSON
against the original local upstream bytes, the pinned legacy Git audit
constants, and the known scientific-release restrictions.

Why a separate check?
    A saved comparison report is not self-authenticating: its upstream files
    might be replaced after the initial comparison, a model might be omitted,
    or the GL historical G-function might accidentally be treated as Cd(M).
    This lightweight checkpoint guards against those mistakes *before* any
    later discussion of packaging independently qualified reference data.

Interpretation of exit status:
    0: Current evidence is internally consistent; no model is qualified.
    1: One or more evidence gates failed; a BLOCKED report was produced.
    2: Malformed invocation or unreadable/unparseable comparison JSON.

This tool is intentionally read-only with respect to source bytes. It never
performs network requests, does not require a compiled BBTC library, and makes
no determination about redistribution rights or physical normalization.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
from typing import Any

# Reuse the original Drag-1b0 parser/source map and Drag-1a pinned digests.
# Do not duplicate model identities, Git hashes, or CSV interpretation rules:
# two independently editable registries could drift and produce false passes.
from compare_reference_drag_sources import (  # noqa: E402
    CD_SOURCES,
    EXPECTED,
    GL_SOURCE,
    LEGACY_REF,
    EvidenceError,
    parse_cd_mach,
    parse_olin_gl,
)


SCHEMA_VERSION = 1
GL_NAME = "GL"
SOURCE_HOST = "https://jbmballistics.com/downloads/"


class PreflightError(ValueError):
    """The comparison report is not a well-formed Drag-1b0 evidence record."""


def exact_keys(report: dict[str, Any]) -> dict[str, dict[str, Any]]:
    """Validate ten distinct model identities without trusting their order.

    The result is keyed only by model names in the previously audited source
    catalog. A duplicated identity must never overwrite another entry. Unknown
    names are equally unsafe: a misspelled identity might mask omitted data.
    """
    entries = report.get("results")
    if not isinstance(entries, list):
        raise PreflightError("comparison results must be a list")
    indexed: dict[str, dict[str, Any]] = {}
    for index, item in enumerate(entries):
        if not isinstance(item, dict) or not isinstance(item.get("model"), str):
            raise PreflightError(f"comparison result {index} lacks a string model name")
        model = item["model"]
        if model in indexed:
            raise PreflightError(f"duplicate model identity: {model}")
        indexed[model] = item
    if set(indexed) != set(EXPECTED):
        missing = sorted(set(EXPECTED) - set(indexed))
        unexpected = sorted(set(indexed) - set(EXPECTED))
        raise PreflightError(f"model roster mismatch: missing={missing}, unexpected={unexpected}")
    return indexed


def check_model(
    name: str,
    original: dict[str, Any],
    source_directory: Path,
) -> dict[str, Any]:
    """Independently verify one named source and its comparison-report claims.

    This does *not* repeat the old-versus-new numeric comparison. It checks
    that the file the previous comparison identified is still byte-identical
    and still parses under the correct physical quantity and structural rules.
    A matching checksum is not a license or physics approval.
    """
    issues: list[str] = []
    is_gl = name == GL_NAME
    filename = GL_SOURCE if is_gl else CD_SOURCES[name]
    expected_rows, expected_blob_sha1 = EXPECTED[name]
    source = source_directory / filename
    digest: str | None = None
    actual_rows: int | None = None

    try:
        raw = source.read_bytes()
        if not raw:
            issues.append("upstream file is empty")
        else:
            digest = hashlib.sha256(raw).hexdigest()
            if original.get("upstream_sha256") != digest:
                issues.append("upstream SHA-256 changed since Drag-1b0 comparison")
            try:
                parsed = parse_olin_gl(raw) if is_gl else parse_cd_mach(raw, filename)
                actual_rows = len(parsed)
            except EvidenceError as exc:
                issues.append(f"source parser rejected data: {exc}")
    except OSError as exc:
        issues.append(f"cannot read upstream evidence {filename}: {exc.strerror or exc}")

    if original.get("legacy_git_blob_sha1") != expected_blob_sha1:
        issues.append("pinned Drag-1a legacy Git blob identity disagrees")
    if original.get("upstream_url") != SOURCE_HOST + filename:
        issues.append("unexpected source URL for identity")
    if original.get("legacy_rows") != expected_rows:
        issues.append("legacy count differs from pinned Drag-1a catalog")
    if original.get("upstream_rows") != expected_rows:
        issues.append("upstream count differs from pinned Drag-1a catalog")
    if actual_rows is not None and actual_rows != expected_rows:
        issues.append("parsed upstream count differs from pinned Drag-1a catalog")
    if original.get("row_counts_equal") is not True:
        issues.append("upstream and legacy row counts were not confirmed equal")
    if original.get("source_physically_qualified") is not False:
        issues.append("source comparison must not assert scientific qualification")
    if original.get("runtime_enabled") is not False:
        issues.append("source comparison must not assert runtime enablement")

    if is_gl:
        # The original Olin table is indexed by velocity, not Mach. A GL
        # ordinate-sequence match cannot turn it into a Cd/Mach dataset.
        if original.get("comparison_type") != "ordered ordinates only; axes have DIFFERENT units":
            issues.append("GL was not compared as a separate historical quantity")
        if original.get("upstream_axis") != "velocity (ft/s)":
            issues.append("GL source velocity-axis units were lost")
        if not isinstance(original.get("disposition"), str) or not original["disposition"].startswith("BLOCKED"):
            issues.append("GL scientific release block is missing")
        if original.get("legacy_structurally_valid") is not False:
            issues.append("the malformed legacy GL data were marked valid")
        if original.get("numeric_match") is True:
            issues.append("GL must not be tagged as a Cd/Mach numeric match")
    else:
        # These are necessary provenance-only checks, never sufficient for a
        # runtime API, coefficient normalization, or scientific qualification.
        if original.get("comparison_type") != "same-order Cd/Mach numeric identity":
            issues.append("Cd/Mach comparison kind is wrong")
        if original.get("numeric_match") is not True:
            issues.append("legacy and upstream numeric sequences disagree")
        if original.get("legacy_structurally_valid") is not True:
            issues.append("pinned legacy table failed its structural audit")
        if original.get("mismatch_count_in_shared_rows") != 0:
            issues.append("comparison recorded numerical mismatches")

    return {
        "model": name,
        "source_file": filename,
        "quantity": "historical_G_vs_velocity_ft_per_s" if is_gl else "candidate_Cd_vs_Mach",
        "parsed_row_count": actual_rows,
        "source_sha256": digest,
        "legacy_blob_sha1": expected_blob_sha1,
        "evidence_consistent": not issues,
        "issues": issues,
        # These fields are HARD-CLOSED. Do not derive them from source
        # comparison booleans, numerical row matches, or a passed checksum.
        "redistribution_rights": "UNREVIEWED",
        "physical_normalization": "UNREVIEWED",
        "scientifically_qualified": False,
        "production_enabled": False,
        "gl_remains_separately_blocked": is_gl,
    }


def preflight(report: dict[str, Any], source_directory: Path, report_sha256: str) -> dict[str, Any]:
    """Build a stable, compact review record; never infer runtime approval.

    Global consistency checks remain separate from per-model checks. An old
    report with a changed revision, absent model, or false production gating
    cannot become green merely because nine local files have matching hashes.
    """
    original = exact_keys(report)
    global_issues: list[str] = []
    if report.get("legacy_ref") != LEGACY_REF:
        global_issues.append("legacy commit does not match pinned Drag-1a baseline")
    if report.get("all_cd_numeric_sequences_match_candidates") is not True:
        global_issues.append("comparison did not confirm all nine Cd/Mach sequences")
    if report.get("any_source_scientifically_qualified") is not False:
        global_issues.append("comparison unexpectedly claimed scientific qualification")
    if report.get("any_builtin_runtime_enabled") is not False:
        global_issues.append("comparison unexpectedly claimed runtime availability")
    if report.get("gl_remains_blocked") is not True:
        global_issues.append("GL is not explicitly blocked")

    # Stable order follows the original immutable Drag-1a roster, not an
    # arbitrary JSON ordering or OS directory traversal order.
    entries = [check_model(name, original[name], source_directory) for name in EXPECTED]
    consistent = not global_issues and all(entry["evidence_consistent"] for entry in entries)
    return {
        "schema_version": SCHEMA_VERSION,
        "milestone": "Drag-1b3a source evidence preflight",
        "result": "EVIDENCE_CONSISTENT_NOT_QUALIFIED" if consistent else "BLOCKED",
        "comparison_report_sha256": report_sha256,
        "pinned_legacy_ref": LEGACY_REF,
        "global_issues": global_issues,
        "models": entries,
        "candidate_cd_model_count": len(CD_SOURCES),
        "historical_g_model_count": 1,
        "all_redistribution_rights_reviewed": False,
        "any_scientifically_qualified": False,
        "any_production_enabled": False,
        "reference_data_embedded": False,
    }


def main() -> int:
    """CLI: read local evidence, write an auditable manifest, enforce exit code."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--comparison", type=Path, required=True,
                        help="saved JSON from compare_reference_drag_sources.py")
    parser.add_argument("--upstream-dir", type=Path, required=True,
                        help="directory with the ten original JBM evidence files")
    parser.add_argument("--output", type=Path,
                        help="optional JSON manifest path outside the repository")
    arguments = parser.parse_args()
    try:
        comparison_bytes = arguments.comparison.read_bytes()
        report = json.loads(comparison_bytes)
        if not isinstance(report, dict):
            raise PreflightError("comparison JSON must be an object")
        result = preflight(report, arguments.upstream_dir,
                           hashlib.sha256(comparison_bytes).hexdigest())
    except (OSError, UnicodeDecodeError, json.JSONDecodeError, PreflightError) as exc:
        print(f"Drag-1b3a invalid evidence: {exc}", file=sys.stderr)
        return 2

    body = json.dumps(result, indent=2, sort_keys=True, ensure_ascii=True) + "\n"
    if arguments.output is not None:
        try:
            arguments.output.parent.mkdir(parents=True, exist_ok=True)
            arguments.output.write_text(body, encoding="utf-8")
        except OSError as exc:
            print(f"Drag-1b3a cannot write manifest: {exc}", file=sys.stderr)
            return 2
    print(body, end="")
    return 0 if result["result"] == "EVIDENCE_CONSISTENT_NOT_QUALIFIED" else 1


if __name__ == "__main__":
    raise SystemExit(main())
