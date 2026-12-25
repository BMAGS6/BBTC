#!/usr/bin/env python3
"""Drag-1a read-only audit of the ten historical BBTC reference-drag CSVs.

Run inside a BBTC clone with its original `main` history available:

    python3 tools/drag/audit_legacy_reference_drag.py > legacy-drag-audit.json

By default the script reads the *pinned legacy commit* via `git show`; it does
not depend on a mutable checkout of main, alter a file, guess units, or repair
malformed records. This is structural/source-identity evidence, not scientific
qualification. Expected GL anomalies are emitted without changing exit status.
"""

from __future__ import annotations

import argparse
from decimal import Decimal, InvalidOperation
import hashlib
import json
import subprocess
import sys
from pathlib import Path

LEGACY_REF = "4c69399aa8c857f4865984cf83ba5fb62819cb2e"

EXPECTED = {
    "G1": (79, "039ca8eb5a5f0d6ab5c9f9a199f711dae68050d6"),
    "G2": (85, "f81bc53e68d59f982b46d7257a552ccdba90aac1"),
    "G5": (76, "3b22fcc5e90c5ee0796628ce8d5bcfcf42ed723b"),
    "G6": (79, "d208948baed7d07595c56ecd59499dc99873b630"),
    "G7": (84, "bfb7ef9b06026df34cb0cf501763b9c3eb6938a1"),
    "G8": (78, "eaf72f1f87364308ab4a810f2428e67f9cc3dbe6"),
    "GI": (81, "b94bd2d21a61b6018d9033afc2afc620edd2d343"),
    "GL": (33, "fe79431d503bc857f90f02e6fc68d1f5ad04970a"),
    "GS": (81, "9a02fadd489e8b40abcb81a5b95049036b2b99bf"),
    "RA4": (87, "f8716043d5beb49e3d66aebde36c4741c7288ebc"),
}


def git_blob_sha(content: bytes) -> str:
    """Calculate Git's byte-exact SHA-1 blob identity without Git I/O."""
    prefix = f"blob {len(content)}\0".encode("ascii")
    return hashlib.sha1(prefix + content).hexdigest()  # noqa: S324 (Git format)


def audit(name: str, content: bytes) -> dict:
    """Scan a legacy file without rearranging or normalizing any input rows."""
    observations: dict = {
        "model": name,
        "path": f"CSV_Files/{name}.csv",
        "blob_sha": git_blob_sha(content),
        "expected_blob_sha": EXPECTED[name][1],
        "blob_matches_baseline": git_blob_sha(content) == EXPECTED[name][1],
        "physical_quantity_qualified": False,
        "structurally_valid": True,
        "parse_errors": [],
        "nonpositive_or_negative": [],
        "duplicate_mach": [],
        "nonincreasing_mach": [],
    }
    records: list[tuple[int, Decimal, Decimal]] = []
    seen: dict[Decimal, tuple[int, Decimal]] = {}

    for line_no, raw in enumerate(content.decode("utf-8").splitlines(), start=1):
        if not raw.strip():
            continue
        columns = raw.split(",")
        if len(columns) != 2:
            observations["parse_errors"].append({"line": line_no, "text": raw})
            continue
        try:
            mach = Decimal(columns[0].strip())
            ordinate = Decimal(columns[1].strip())
        except InvalidOperation:
            observations["parse_errors"].append({"line": line_no, "text": raw})
            continue
        if not mach.is_finite() or not ordinate.is_finite():
            observations["parse_errors"].append({"line": line_no, "text": raw})
            continue
        if mach < 0 or ordinate <= 0:
            observations["nonpositive_or_negative"].append({"line": line_no})
        if mach in seen:
            old_line, old_ordinate = seen[mach]
            observations["duplicate_mach"].append({
                "line": line_no,
                "prior_line": old_line,
                "mach": str(mach),
                "prior_ordinate": str(old_ordinate),
                "ordinate": str(ordinate),
            })
        else:
            seen[mach] = (line_no, ordinate)
        if records and mach <= records[-1][1]:
            observations["nonincreasing_mach"].append({
                "line": line_no,
                "prior_line": records[-1][0],
                "mach": str(mach),
                "prior_mach": str(records[-1][1]),
            })
        records.append((line_no, mach, ordinate))

    observations["record_count"] = len(records)
    observations["expected_record_count"] = EXPECTED[name][0]
    observations["mach_min"] = str(min((r[1] for r in records), default=0))
    observations["mach_max"] = str(max((r[1] for r in records), default=0))
    observations["structurally_valid"] = not any(
        observations[key] for key in (
            "parse_errors", "nonpositive_or_negative", "duplicate_mach",
            "nonincreasing_mach",
        )
    ) and len(records) >= 2
    return observations


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--legacy-ref", default=LEGACY_REF,
                        help="Pinned historical Git ref (default: audited commit)")
    parser.add_argument("--csv-directory", type=Path,
                        help="Use explicit local CSV files instead of git show")
    parser.add_argument("--strict", action="store_true",
                        help="Fail for any malformed table, including known GL")
    args = parser.parse_args()
    outputs = []

    for name in EXPECTED:
        path = f"CSV_Files/{name}.csv"
        if args.csv_directory is not None:
            content = (args.csv_directory / f"{name}.csv").read_bytes()
        else:
            content = subprocess.check_output(
                ["git", "show", f"{args.legacy_ref}:{path}"]
            )
        outputs.append(audit(name, content))

    report = {
        "source": args.legacy_ref if args.csv_directory is None
                  else str(args.csv_directory),
        "analysis": "structural and Git-blob identity only; not qualification",
        "models": outputs,
    }
    json.dump(report, sys.stdout, indent=2, ensure_ascii=True)
    sys.stdout.write("\n")

    baseline_ok = all(
        r["blob_matches_baseline"]
        and r["record_count"] == r["expected_record_count"] for r in outputs
    )
    if not baseline_ok:
        print("Audited source does not match the pinned historical dataset", file=sys.stderr)
        return 1
    if args.strict and any(not r["structurally_valid"] for r in outputs):
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
