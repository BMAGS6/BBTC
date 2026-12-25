#!/usr/bin/env python3
"""Offline regression suite for the Drag-1b0 provenance comparison utility.

These synthetic inputs are *not* source qualification data, real drag curves,
or projectile/trajectory examples. They exercise parsing, identity checks,
error rejection, and the deliberate semantic separation between Cd(Mach)
and a velocity-indexed G function. No network or Git history is required.

Usage from the BBTC repository root::

    python3 -m unittest discover -s tests \
        -p test_drag_reference_source_comparison.py -v
"""

from __future__ import annotations

from decimal import Decimal
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

# Import the CLI without installing a package or modifying the user shell's
# PYTHONPATH. This location is relative to this test file, not the cwd.
SCRIPT_DIR = Path(__file__).resolve().parent.parent / "tools" / "drag"
sys.path.insert(0, str(SCRIPT_DIR))

import compare_reference_drag_sources as module  # noqa: E402


class DecimalSourceParsingTests(unittest.TestCase):
    """Prove that formatting is normalized but numeric content is not."""

    def test_tab_and_comma_formats(self) -> None:
        a = module.parse_cd_mach(b"0.00\t0.500\n0.5\t0.6\n", "tabs")
        b = module.parse_cd_mach(b"0, 0.5\n0.50, 0.600\n", "commas")
        self.assertEqual(a, b)
        self.assertEqual(a[0], (Decimal("0"), Decimal("0.5")))

    def test_numeric_changes_are_not_rounded_away(self) -> None:
        rows = module.parse_cd_mach(b"0.0, 0.50000\n1.0, 0.60001\n", "src")
        reference = module.parse_cd_mach(b"0.0, 0.50000\n1.0, 0.60000\n", "ref")
        result = module.compare_cd_rows("SYNTHETIC", rows, reference)
        self.assertFalse(result["numeric_match"])
        self.assertEqual(result["mismatch_count_in_shared_rows"], 1)
        self.assertTrue(result["first_mismatches"][0]["mach_equal"])
        self.assertFalse(result["first_mismatches"][0]["cd_equal"])

    def test_mismatched_row_counts_fail(self) -> None:
        shorter = module.parse_cd_mach(b"0 0.5\n1 0.6\n", "short")
        longer = module.parse_cd_mach(b"0 0.5\n1 0.6\n2 0.7\n", "long")
        result = module.compare_cd_rows("SYNTHETIC", shorter, longer)
        self.assertFalse(result["numeric_match"])
        self.assertFalse(result["row_counts_equal"])

    def test_unsafe_tables_rejected(self) -> None:
        bad = [
            b"0 0.5\n0 0.6\n",  # duplicate
            b"1 0.5\n0 0.6\n",  # inversion
            b"0 0.5\n1 0.0\n",  # nonpositive ordinate
            b"0 0.5\n1 NaN\n",  # invalid nonfinite
            b"0 0.5\n1 inf\n",  # invalid nonfinite
            b"0 0.5\n1 0.6\n<html>broken</html>\n",  # HTML/error page
            b"0 0.5\n1 0.6 0.7\n",  # wrong column count
        ]
        for raw in bad:
            with self.subTest(raw=raw):
                with self.assertRaises(module.EvidenceError):
                    module.parse_cd_mach(raw, "invalid")


class OlinGLParsingTests(unittest.TestCase):
    """Test the real archive's historical table layout using invented values."""

    OLING = (
        b"V\tG1\tG5\tG6\tGL\n"
        b" 400 0.10 0.20 0.30 0.40\n"
        b" 500 0.11 0.21 0.31 0.41\n"
        b" 600 0.12* 0.22 0.32 0.42\n"
        b" 700 0.13 0.23 0.33 **\n"
        b"* Annotation to a different column.\n"
    )

    def test_gl_is_velocity_indexed(self) -> None:
        actual = module.parse_olin_gl(self.OLING)
        self.assertEqual(len(actual), 3)
        self.assertEqual(actual[0], (Decimal("400"), Decimal("0.40")))
        self.assertEqual(actual[-1], (Decimal("600"), Decimal("0.42")))

    def test_gl_ordinate_comparison_does_not_compare_axes(self) -> None:
        old = [(Decimal("0.25"), Decimal("0.40")),
               (Decimal("0.50"), Decimal("0.41")),
               (Decimal("0.80"), Decimal("0.42"))]
        result = module.compare_gl_ordinates(old, module.parse_olin_gl(self.OLING))
        self.assertTrue(result["ordinate_sequence_match"])
        self.assertFalse(result["source_physically_qualified"])
        self.assertEqual(result["upstream_axis"], "velocity (ft/s)")
        self.assertIn("BLOCKED", result["disposition"])

    def test_gl_bad_header_and_nonpositive_value_rejected(self) -> None:
        with self.assertRaises(module.EvidenceError):
            module.parse_olin_gl(b"Mach G1 G5 G6 GL\n400 1 1 1 1\n")
        with self.assertRaises(module.EvidenceError):
            module.parse_olin_gl(self.OLING.replace(b"0.41", b"-0.41"))

    def test_malformed_legacy_gl_is_preserved(self) -> None:
        raw = b"0.5,0.6\n0.5,0.7\n0.3,0.8\n"
        result = module.parse_raw_legacy_csv(raw, "GL")
        self.assertEqual(len(result), 3)
        self.assertEqual(result[1][0], Decimal("0.5"))
        self.assertEqual(result[2][0], Decimal("0.3"))


class MappingTests(unittest.TestCase):
    """Detect accidental omissions when the pinned legacy registry changes."""

    def test_source_mapping_is_exactly_nine_cd_plus_gl(self) -> None:
        self.assertEqual(set(module.CD_SOURCES), set(module.EXPECTED) - {"GL"})
        self.assertEqual(len(set(module.CD_SOURCES.values())), 9)
        self.assertEqual(module.GL_SOURCE, "olin.txt")


class CollectionTests(unittest.TestCase):
    """Prove the CLI report preserves qualification gates across ten models.

    Mocked old Git evidence keeps the test independent of real legacy history;
    the Drag-1a script performs actual byte-level checking in production.
    """

    def test_evidence_collection_and_cd_mismatch_gate(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for filename in module.CD_SOURCES.values():
                (root / filename).write_bytes(b"0.0 0.5\n1.0 0.6\n")
            (root / module.GL_SOURCE).write_bytes(
                b"V G1 G5 G6 GL\n400 0.1 0.2 0.3 0.4\n"
                b"500 0.1 0.2 0.3 0.5\n"
            )

            def raw_legacy(model: str, _ref: str) -> bytes:
                if model == "GL":
                    return b"0.4,0.4\n0.8,0.5\n"
                return b"0.0,0.5\n1.0,0.6\n"

            def trusted_baseline(model: str, _data: bytes) -> dict:
                return {
                    "blob_matches_baseline": True,
                    "record_count": module.EXPECTED[model][0],
                    "blob_sha": module.EXPECTED[model][1],
                    "structurally_valid": model != "GL",
                }

            with mock.patch.object(module, "legacy_bytes_at_ref", raw_legacy), \
                 mock.patch.object(module, "audit", trusted_baseline):
                report = module.collect(root, "invented-test-ref")
                self.assertEqual(len(report["results"]), 10)
                self.assertTrue(report["all_cd_numeric_sequences_match_candidates"])
                self.assertFalse(report["any_source_scientifically_qualified"])
                self.assertTrue(report["gl_remains_blocked"])

                (root / "mcg1.txt").write_bytes(b"0.0 0.5\n1.0 0.61\n")
                changed = module.collect(root, "invented-test-ref")
                self.assertFalse(changed["all_cd_numeric_sequences_match_candidates"])
                self.assertFalse(changed["results"][0]["numeric_match"])



if __name__ == "__main__":
    unittest.main()
