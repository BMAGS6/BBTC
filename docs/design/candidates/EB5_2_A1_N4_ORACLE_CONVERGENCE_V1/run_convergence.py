#!/usr/bin/env python3
"""A1-N4 reference-precision convergence for immutable V3 holdout witnesses.

Research only. This tests the *reference calculation* at multiple Decimal
precisions. It does not test, modify, or certify the production C evaluator.

Every native hexadecimal witness is decoded to an exact Fraction. No Python
binary64 conversion occurs, even for native x87 long double inputs.
"""
from __future__ import annotations

from collections import Counter
from decimal import Decimal, localcontext
from fractions import Fraction
from pathlib import Path
import hashlib
import importlib.util
import sys

HERE = Path(__file__).resolve().parent
PILOT = HERE.parent / "EB5_2_A1_N4_INDEPENDENT_HOLDOUT_PILOT_V1" / "independent_model.py"
PILOT_SHA256 = "b3dad2b2d15f6ef2480a031a8f6efe928883f9748561b00a9d1af064fe4f7983"

RADIUS = 6_356_766
BOUNDARIES = (11_000, 20_000, 32_000, 47_000, 51_000, 71_000)
BASE_HEIGHTS = (0, *BOUNDARIES)
LAPSES = ("-0.0065", "0", "0.001", "0.0028", "0", "-0.0028", "-0.002")
MASS_RATIOS = (
    "1.000000", "0.999996", "0.999989", "0.999971", "0.999941",
    "0.999909", "0.999870", "0.999829", "0.999786", "0.999741",
    "0.999694", "0.999641", "0.999579",
)
FAMILIES = {"float": 24, "double": 53, "long_double": 64}
OUTPUTS = ("T_kinetic_K", "p_Pa", "rho_kg_m3", "a_formal_m_s")
PRECISIONS = (80, 110, 160, 220)
# Diagnostic screening only, NOT an accepted accuracy or global-error limit.
REFERENCE_CONVERGENCE_RELATIVE_SCREEN = Decimal("1e-90")

# Exact native inputs extracted from the Arch x86-64 A1-N4 second-seed
# overall maxima; all 12 rows in the preceding holdout witness report.
# The order and hex representation are part of this research package.
WITNESSES = (
    ("double", "a_formal_m_s", "0x4236ce1676725p-34"),
    ("double", "p_Pa", "0x8c3cfc3f1182dp-35"),
    ("double", "rho_kg_m3", "0x158588aeb80ec3p-39"),
    ("double", "T_kinetic_K", "0x27cb7fffffffp-29"),
    ("float", "a_formal_m_s", "0x9d927fp-7"),
    ("float", "p_Pa", "0x13c69p+0"),
    ("float", "rho_kg_m3", "0x9f0e9bp-7"),
    ("float", "T_kinetic_K", "0x4f7e7fp-6"),
    ("long_double", "a_formal_m_s", "0x13a7400000000001p-44"),
    ("long_double", "p_Pa", "0xa7f7fffffffffffp-43"),
    ("long_double", "rho_kg_m3", "0xa7f7fffffffffffp-43"),
    ("long_double", "T_kinetic_K", "0x280a00000000001p-41"),
)

if not __debug__:
    raise RuntimeError("Research self-checks must not run with Python -O")


def load_published_oracle():
    """Check a published source fingerprint, then import it read-only."""
    if not PILOT.is_file() or hashlib.sha256(PILOT.read_bytes()).hexdigest() != PILOT_SHA256:
        raise RuntimeError("Published A1-N4 pilot oracle fingerprint differs")
    sys.dont_write_bytecode = True
    spec = importlib.util.spec_from_file_location("a1_n4_published_independent_model", PILOT)
    if spec is None or spec.loader is None:
        raise RuntimeError("Unable to import published A1-N4 pilot oracle")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def fraction_from_hex(value: str) -> Fraction:
    """Decode a canonical binary-hex literal exactly; no float conversion."""
    mantissa, sep, exponent = value.lower().partition("p")
    if not sep or not mantissa.startswith("0x"):
        raise ValueError(f"Invalid native hexadecimal literal: {value!r}")
    left, dot, right = mantissa[2:].partition(".")
    if not left or (dot and not right):
        raise ValueError(f"Malformed native hexadecimal mantissa: {value!r}")
    n = int(left + right, 16)
    if n == 0:
        return Fraction(0)
    shift = int(exponent) - 4 * len(right)
    return Fraction(n << shift, 1) if shift >= 0 else Fraction(n, 1 << (-shift))


def floor_log2(x: Fraction) -> int:
    """Exact floor(log2(x)) for positive rational x."""
    if x <= 0:
        raise ValueError("Nonpositive binary logarithm argument")
    n, d = x.numerator, x.denominator
    e = n.bit_length() - d.bit_length()
    if (n < (d << e)) if e >= 0 else ((n << (-e)) < d):
        e -= 1
    return e


def native_ceil(x: Fraction, significand_bits: int) -> tuple[Fraction, Fraction]:
    """Upward round positive x and return (predecessor, cutoff) exactly.

    Our six positive geometric layer cutoffs are not powers of two. Verify
    both represented sides of the ideal transition before using them.
    """
    spacing_exponent = floor_log2(x) - significand_bits + 1
    step = (Fraction(1 << spacing_exponent) if spacing_exponent >= 0 else
            Fraction(1, 1 << (-spacing_exponent)))
    k = -(-x.numerator * step.denominator // (x.denominator * step.numerator))
    cutoff = k * step
    predecessor = (k - 1) * step
    if predecessor >= x or cutoff < x or cutoff - predecessor != step:
        raise AssertionError("Native boundary ceil is inconsistent")
    if floor_log2(predecessor) != floor_log2(cutoff):
        raise AssertionError("Unexpected power-of-two transition in boundary audit")
    return predecessor, cutoff


def exact_layer(z: Fraction) -> int:
    if not 0 <= z <= 86_000:
        raise ValueError("Outside direct A1 domain")
    return sum((RADIUS - h) * z >= RADIUS * h for h in BOUNDARIES)


def target_cases(published):
    """Return reproducible labeled, deduplicated native-precision cases."""
    cases: dict[tuple[str, Fraction], set[str]] = {}

    def add(family: str, z: Fraction, label: str):
        if not 0 <= z <= 86_000:
            raise ValueError("Generated out-of-domain test input")
        cases.setdefault((family, z), set()).add(label)

    for family, output, literal in WITNESSES:
        z = fraction_from_hex(literal)
        if z != published.from_hex(literal):
            raise AssertionError("Hex decoder disagrees with published independent decoder")
        add(family, z, f"witness:{output}:{literal}")

    for family, p in FAMILIES.items():
        for h in BOUNDARIES:
            below, above = native_ceil(Fraction(RADIUS * h, RADIUS - h), p)
            if (RADIUS - h) * below >= RADIUS * h:
                raise AssertionError("Below-threshold value classified above")
            if (RADIUS - h) * above < RADIUS * h:
                raise AssertionError("Cutoff value classified below")
            add(family, below, f"before_layer:{h}")
            add(family, above, f"at_layer:{h}")
        for z in range(80_000, 86_001, 500):
            add(family, Fraction(z), f"mass_knot:{z}")
        for z in (0, 80_000, 86_000):
            add(family, Fraction(z), f"domain:{z}")

    return sorted(((family, z, ";".join(sorted(labels)))
                   for (family, z), labels in cases.items()),
                  key=lambda t: (t[0], t[1]))


def evaluate(z: Fraction, digits: int) -> tuple[int, tuple[Decimal, ...]]:
    """Evaluate the accepted D01-D09 formula at the requested Decimal precision.

    This is a PRECISION-PARAMETERIZED RE-EXPRESSION of the existing model,
    not a second independent scientific oracle and not interval arithmetic.
    The known nominal printed constants and linear mass-ratio interpolation
    are intentionally preserved, including the direct A1 86 km endpoint.
    """
    which = exact_layer(z)
    with localcontext() as ctx:
        ctx.prec = digits
        zz = Decimal(z.numerator) / Decimal(z.denominator)
        geopotential = Decimal(RADIUS) * zz / (Decimal(RADIUS) + zz)
        g = Decimal("9.80665") * Decimal("28.9644") / Decimal("8314.32")
        current_t = Decimal("288.15")
        current_p = Decimal("101325")
        for i in range(which):
            delta = Decimal(BASE_HEIGHTS[i + 1] - BASE_HEIGHTS[i])
            lapse = Decimal(LAPSES[i])
            next_t = current_t + lapse * delta
            if lapse:
                factor = (-g / lapse) * (next_t / current_t).ln()
            else:
                factor = -g * delta / current_t
            current_p *= factor.exp()
            current_t = next_t
        offset = geopotential - Decimal(BASE_HEIGHTS[which])
        lapse = Decimal(LAPSES[which])
        molecular_t = current_t + lapse * offset
        if lapse:
            exponent = (-g / lapse) * (molecular_t / current_t).ln()
        else:
            exponent = -g * offset / current_t
        pressure = current_p * exponent.exp()
        ratio = Decimal(1)
        if z > 80_000:
            index = min(11, (int(z) - 80_000) // 500)
            left = Decimal(80_000 + index * 500)
            alpha = (zz - left) / Decimal(500)
            a = Decimal(MASS_RATIOS[index])
            b = Decimal(MASS_RATIOS[index + 1])
            ratio = a + (b - a) * alpha
        temperature = molecular_t * ratio
        density = pressure * Decimal("28.9644") / (Decimal("8314.32") * molecular_t)
        sound = (Decimal("1.40") * Decimal("8314.32") * molecular_t /
                 Decimal("28.9644")).sqrt()
        return which, (temperature, pressure, density, sound)


def output_ulp(value: Decimal, p: int) -> Decimal:
    """Output-normalized ULP consistent with A1-N4 positive-normal outputs."""
    if value <= 0:
        raise AssertionError("Atmosphere model returned nonpositive output")
    expo = floor_log2(Fraction(*value.as_integer_ratio()))
    return Decimal(2) ** (expo - (p - 1))


def run() -> None:
    published = load_published_oracle()
    cases = target_cases(published)
    types = Counter(label.split(":", 1)[0] for _f, _z, labels in cases
                    for label in labels.split(";"))
    print("===== A1-N4 PARAMETERIZED ORACLE PRECISION AUDIT V1 =====")
    print(f"case_count={len(cases)}; witness_labels={types['witness']}; "
          f"boundary_side_labels={types['before_layer'] + types['at_layer']}; "
          f"mass_knot_labels={types['mass_knot']}")
    print("digits=80,110,160,220; same accepted source decimals and equations")
    print("WARNING: same-model convergence, not independent interval certification")
    print("CASE,family,z_decimal,layer,labels,max_80_vs_220_ulp,"
          "max_110_vs_220_ulp,max_160_vs_220_ulp,max_110_vs_220_relative,"
          "max_published110_vs_220_relative")
    worst_110 = Decimal(0)
    worst_published = Decimal(0)
    with localcontext() as ctx:
        ctx.prec = 250
        for family, z, labels in cases:
            results = {prec: evaluate(z, prec) for prec in PRECISIONS}
            baseline_layer, baseline = published.reference(z)
            if any(n != exact_layer(z) for n, _ in results.values()) or baseline_layer != exact_layer(z):
                raise AssertionError(f"Layer disagreement at {family}:{z}")
            ideal = results[220][1]
            scales = tuple(output_ulp(v, FAMILIES[family]) for v in ideal)
            def max_ulp(precision: int) -> Decimal:
                return max(abs(a - b) / s for a, b, s in
                           zip(results[precision][1], ideal, scales, strict=True))
            relative_110 = max(abs(a - b) / b for a, b in
                               zip(results[110][1], ideal, strict=True))
            relative_published = max(abs(a - b) / b for a, b in
                                     zip(baseline, ideal, strict=True))
            worst_110 = max(worst_110, relative_110)
            worst_published = max(worst_published, relative_published)
            altitude = Decimal(z.numerator) / Decimal(z.denominator)
            print(f"CASE,{family},{altitude:.18f},{baseline_layer},{labels},"
                  f"{max_ulp(80):.6E},{max_ulp(110):.6E},{max_ulp(160):.6E},"
                  f"{relative_110:.6E},{relative_published:.6E}")
    print(f"max_110_vs_220_relative={worst_110:.9E}")
    print(f"max_published110_vs_220_relative={worst_published:.9E}")
    if worst_110 > REFERENCE_CONVERGENCE_RELATIVE_SCREEN:
        raise AssertionError("Parameterized oracle precision convergence screening failed")
    if worst_published > REFERENCE_CONVERGENCE_RELATIVE_SCREEN:
        raise AssertionError("Published 110-digit pilot oracle precision screening failed")
    print("===== A1-N4 ORACLE PRECISION CONVERGENCE SCREEN PASS =====")
    print("NOTE: empirical precision stability on selected samples only;")
    print("      no independent algorithm, certified interval bound, V3 or C23 API acceptance.")


if __name__ == "__main__":
    run()
