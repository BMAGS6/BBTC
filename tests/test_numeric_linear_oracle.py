"""Independent unit tests for Drag-1b2's Fraction-based measurement code.

These tests verify the ORACLE itself, not the BBTC implementation. Cases use
hand-computable binary rational answers and independent format identities so
an incorrect reporting tool cannot provide a false sense of qualification.
"""

from fractions import Fraction
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "drag"))

from qualify_linear_table import (  # noqa: E402
    Format,
    OracleError,
    corpus,
    floor_log2_positive,
    hexadecimal_to_fraction,
    interpolation_exact,
    ordinate_cancellation_indicator,
    power_two,
    ulp_at,
)


class ExactHexTests(unittest.TestCase):
    """Check both normalized C hex floats and extended x87 forms."""

    def test_hexadecimal_fraction_and_signed_zero(self):
        self.assertEqual(hexadecimal_to_fraction("0x1.8p-2"), Fraction(3, 8))
        self.assertEqual(hexadecimal_to_fraction("-0xf.fp+1"), Fraction(-255, 8))
        self.assertEqual(hexadecimal_to_fraction("-0x0p+0"), Fraction(0))

    def test_long_double_beyond_double_is_exact(self):
        self.assertEqual(hexadecimal_to_fraction("0x8.000000000000001p+0"),
                         Fraction(1 << 63 | 1, 1 << 60))
        self.assertEqual(hexadecimal_to_fraction("0x1p+16380"),
                         Fraction(1 << 16380))

    def test_hex_rejects_not_finite_or_untrusted_text(self):
        for token in ("nan", "infinity", "1.0", "0x1p+0garbage", "0x1p+0;"):
            with self.subTest(token=token):
                with self.assertRaises(OracleError):
                    hexadecimal_to_fraction(token)


class ExactMathTests(unittest.TestCase):
    """Check rational interpolation, binary exponents, and ULP definitions."""

    def test_exact_fraction_instead_of_rounded_float(self):
        self.assertEqual(interpolation_exact(
            Fraction(0), Fraction(0), Fraction(3), Fraction(1), Fraction(1)
        ), Fraction(1, 3))

    def test_fraction_cancellation(self):
        self.assertEqual(interpolation_exact(
            Fraction(-1), Fraction(-3), Fraction(1), Fraction(3), Fraction(0)
        ), Fraction(0))

    def test_log_floor_and_powers(self):
        self.assertEqual(power_two(-3), Fraction(1, 8))
        self.assertEqual(floor_log2_positive(Fraction(3, 4)), -1)
        self.assertEqual(floor_log2_positive(Fraction(1, 8)), -3)
        self.assertEqual(floor_log2_positive(Fraction(1023, 1024)), -1)

    def test_normal_and_subnormal_ulp(self):
        double = Format(2, 53, -1021, 1024)
        self.assertEqual(ulp_at(Fraction(1), double), power_two(-52))
        self.assertEqual(ulp_at(Fraction(0), double), power_two(-1074))
        self.assertEqual(ulp_at(power_two(-1073), double), power_two(-1074))
        self.assertEqual(ulp_at(Fraction(2), double), power_two(-51))

    def test_ordinate_cancellation_indicator_no_cancellation(self):
        """A same-sign weighted sum has unit cancellation indicator."""
        self.assertEqual(
            ordinate_cancellation_indicator(
                Fraction(0), Fraction(2), Fraction(2), Fraction(6),
                Fraction(1), Fraction(4)
            ),
            Fraction(1),
        )

    def test_ordinate_cancellation_indicator_strong_cancellation(self):
        """An almost cancelling sum has a large *exact* indicator."""
        delta = Fraction(1, 1 << 20)
        result = delta / 2
        self.assertEqual(
            ordinate_cancellation_indicator(
                Fraction(0), Fraction(1), Fraction(2), -Fraction(1) + delta,
                Fraction(1), result
            ),
            (Fraction(1) - delta / 2) / (delta / 2),
        )

    def test_ordinate_cancellation_indicator_zero_and_invalid(self):
        """Exact zero has no finite relative error or cancellation ratio."""
        self.assertIsNone(ordinate_cancellation_indicator(
            Fraction(0), Fraction(1), Fraction(2), Fraction(-1),
            Fraction(1), Fraction(0)
        ))
        with self.assertRaises(OracleError):
            ordinate_cancellation_indicator(
                Fraction(1), Fraction(1), Fraction(1), Fraction(2),
                Fraction(1), Fraction(1)
            )

    def test_reject_invalid_intervals(self):
        with self.assertRaises(OracleError):
            interpolation_exact(Fraction(1), Fraction(2), Fraction(1),
                                Fraction(3), Fraction(1))
        with self.assertRaises(OracleError):
            interpolation_exact(Fraction(0), Fraction(0), Fraction(2),
                                Fraction(2), Fraction(3))

    def test_corpus_determinism_and_type_ranges(self):
        fmt = Format(2, 24, -125, 128)
        first = corpus(fmt, "f", 100, 12345)
        self.assertEqual(first, corpus(fmt, "f", 100, 12345))
        self.assertNotEqual(first, corpus(fmt, "f", 100, 12346))
        self.assertEqual(len(first), 109)
        self.assertIn("-MAX", first[2])


if __name__ == "__main__":
    unittest.main()
