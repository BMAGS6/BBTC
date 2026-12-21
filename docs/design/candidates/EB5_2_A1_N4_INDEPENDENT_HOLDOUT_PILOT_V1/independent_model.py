#!/usr/bin/env python3
"""Independent high-precision definition of accepted BBTC dry USSA76 A1.

This module is a *mathematical oracle*, not an implementation of C23 V3.
It deliberately does NOT import any earlier BBTC Python oracle, numerical
attribution code, C constant tables, or evaluator implementation. All source
numbers and equations are written here from the accepted A1-N2D D01–D09
scientific convention. The research runner verifies the old source files
remain unchanged, but never calls their Python reference functions.

All computations are Decimal (110-digit work context). The native input is
first parsed as an exact rational from a hexadecimal string, then rounded
only when converting that rational to the Decimal work context. The separate
exact-input layer comparison operates on Fraction, NOT on rounded H(z).

This oracle is an independent computational implementation, not an interval-
arithmetic proof: 110 digits do not certify that every printed oracle digit
has a rigorous error bound. A1-N5 will require formal analytical review.
"""
from __future__ import annotations

from decimal import Decimal, localcontext
from fractions import Fraction
import re

RADIX = 2
RADIUS_M = 6_356_766
BASE_H = (0, 11_000, 20_000, 32_000, 47_000, 51_000, 71_000)
LAPSE = ("-0.0065", "0", "0.001", "0.0028", "0", "-0.0028", "-0.002")
MOLECULAR_RATIOS = (
    "1.000000", "0.999996", "0.999989", "0.999971", "0.999941",
    "0.999909", "0.999870", "0.999829", "0.999786", "0.999741",
    "0.999694", "0.999641", "0.999579",
)
G0 = Decimal("9.80665")
M0 = Decimal("28.9644")
RSTAR = Decimal("8314.32")
GAMMA = Decimal("1.40")
T0 = Decimal("288.15")
P0 = Decimal("101325")

_HEX = re.compile(r"^([+-]?)0x([0-9a-f]+)(?:\.([0-9a-f]*))?p([+-]?\d+)$", re.I)


def from_hex(value: str) -> Fraction:
    """Decode a C `%a` / `%La` value without Python binary64 demotion.

    A decimal 'float(...)' conversion would discard up to 11 significand bits
    of x87 `long double`. Instead, reconstruct an exact integer times 2**exp.
    """
    m = _HEX.fullmatch(value)
    if m is None:
        raise ValueError(f"Invalid exact binary input: {value!r}")
    sign, whole, frac, exponent = m.groups()
    frac = frac or ""
    numerator = int(whole + frac, 16)
    x = Fraction(numerator, 16 ** len(frac))
    e = int(exponent)
    x = x * (2 ** e) if e >= 0 else x / (2 ** (-e))
    return -x if sign else x


def exact_layer(z: Fraction) -> int:
    """Return 1976 lower-layer index for the exact represented geometric z.

    D02 explicitly forbids choosing a layer by an intermediate *rounded*
    geopotential altitude. As R-Hb > 0, each rational comparison is exactly
    equivalent to H(z) >= Hb; a boundary belongs to the upper/new layer.
    """
    if z < 0 or z > 86_000:
        raise ValueError("Direct A1 geometric altitude outside approved domain")
    return sum((RADIUS_M - h) * z >= RADIUS_M * h for h in BASE_H[1:])


def to_decimal(r: Fraction) -> Decimal:
    """Convert a finite exact rational within the caller's Decimal context."""
    return Decimal(r.numerator) / Decimal(r.denominator)


def reference(z: Fraction) -> tuple[int, tuple[Decimal, ...]]:
    """Calculate four ideal-model outputs from *printed nominal decimals*.

    Return (layer, (kinetic_temperature_K, pressure_Pa, density_kg_m3,
    formal_sound_speed_m_s)). No humidity, wind, high atmosphere, or physical
    acoustic continuum validity is claimed.

    The seven pressure bases are independently integrated from P0/T0 using
    the lapse-rate hydrostatic law at the **geopotential** layer boundaries.
    Consequently the oracle does NOT borrow V3's fixed native pressure-base
    literals (a crucial independence property for holdout verification).
    """
    layer = exact_layer(z)
    with localcontext() as ctx:
        ctx.prec = 110
        zz = to_decimal(z)
        radius = Decimal(RADIUS_M)
        geopotential_h = radius * zz / (radius + zz)
        grav_mass_over_r = G0 * M0 / RSTAR
        bases_t = [T0]
        bases_p = [P0]
        for i in range(len(LAPSE) - 1):
            change = Decimal(BASE_H[i + 1] - BASE_H[i])
            lapse = Decimal(LAPSE[i])
            t = bases_t[-1]
            p = bases_p[-1]
            new_t = t + lapse * change
            if lapse == 0:
                new_p = p * (-grav_mass_over_r * change / t).exp()
            else:
                # Strictly positive layer temperatures in the A1 domain.
                new_p = p * ((-grav_mass_over_r / lapse) * (new_t / t).ln()).exp()
            bases_t.append(new_t)
            bases_p.append(new_p)

        base_h = Decimal(BASE_H[layer])
        delta_h = geopotential_h - base_h
        lapse = Decimal(LAPSE[layer])
        molecular_t = bases_t[layer] + lapse * delta_h
        if lapse == 0:
            pressure = bases_p[layer] * (-grav_mass_over_r * delta_h / bases_t[layer]).exp()
        else:
            pressure = bases_p[layer] * ((-grav_mass_over_r / lapse) *
                                        (molecular_t / bases_t[layer]).ln()).exp()

        ratio = Decimal(1)
        if z > 80_000:
            # D03: *geometric*-altitude interpolation of 13 exact nominal
            # decimals. D04: final direct-A1 endpoint is q(86000)=0.999579.
            k = min(11, (int(z) - 80_000) // 500)
            low = Decimal(80_000 + 500 * k)
            frac = (zz - low) / Decimal(500)
            q0 = Decimal(MOLECULAR_RATIOS[k])
            q1 = Decimal(MOLECULAR_RATIOS[k + 1])
            ratio = q0 + (q1 - q0) * frac

        kinetic_t = molecular_t * ratio
        density = pressure * M0 / (RSTAR * molecular_t)
        sound = (GAMMA * RSTAR * molecular_t / M0).sqrt()
        return layer, (kinetic_t, pressure, density, sound)
