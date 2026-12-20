#!/usr/bin/env python3
"""Reproduce the USSA76 lower/upper 86-km *printed-data* comparison.

This is a research cross-check, NOT an accepted reference atmosphere.
Calculations use exact decimal interpretations of printed constants with
high-precision transcendental functions for lower-layer hydrostatic laws.
The two scenarios intentionally preserve an unresolved Table 9 He exponent.

No network access, production C source, environmental assumptions, or
user-specific state are involved. The output is deterministic for Python's
Decimal implementation at the fixed precision selected below.
"""

import argparse
import csv
from decimal import Decimal, localcontext
from io import StringIO
from pathlib import Path

D = Decimal
R0 = D("6356766")                 # metres; USSA76 earth radius
G0 = D("9.80665")                 # m / s^2
M0 = D("28.9644")                 # kg / kmol
RSTAR = D("8314.32")              # J / (kmol K); textual specification, not misprinted Table 2
K_BOLTZ = D("1.380622e-23")        # J / K (1976 source-defined)
N_AVOGADRO = D("6.022169e26")     # entities / kmol (1976 source-defined)
T7 = D("186.8673")                # kelvin; 86-km upper boundary

BASE_HEIGHTS_M = tuple(map(D, ("0", "11000", "20000", "32000", "47000", "51000", "71000")))
LAPSES_K_PER_M = tuple(map(D, ("-0.0065", "0", "0.001", "0.0028", "0", "-0.0028", "-0.002")))

# Table 9 numbers, except the disputed helium exponent; use the five known
# model species at z=86 km. Atomic hydrogen has a different source anchor.
SPECIES_NUMBER_DENSITIES = {
    "N2": D("1.129794e20"),
    "O": D("8.6e16"),
    "O2": D("3.030898e19"),
    "Ar": D("1.351400e18"),
}
SPECIES_MOLAR_MASSES = {
    "N2": D("28.0134"),
    "O": D("15.9994"),  # half the published O2 molecular weight
    "O2": D("31.9988"),
    "Ar": D("39.948"),
    "He": D("4.0026"),
}


def lower_86km():
    """Return the A1 endpoint from exact decimal inputs and hydrostatic laws."""
    h86 = R0 * D("86000") / (R0 + D("86000"))
    heights = BASE_HEIGHTS_M + (h86,)
    temperature = D("288.15")
    pressure = D("101325")
    for index, lapse in enumerate(LAPSES_K_PER_M):
        dh = heights[index + 1] - heights[index]
        next_temperature = temperature + lapse * dh
        if lapse == 0:
            exponent = -G0 * M0 * dh / (RSTAR * temperature)
            pressure *= exponent.exp()
        else:
            exponent = -G0 * M0 / (RSTAR * lapse)
            pressure *= (exponent * (next_temperature / temperature).ln()).exp()
        temperature = next_temperature
    rho = pressure * M0 / (RSTAR * temperature)
    return {
        "geopotential_altitude_m": h86,
        "molecular_temperature_k": temperature,
        "kinetic_temperature_6decimal_k": temperature * D("0.999579"),
        "kinetic_temperature_7decimal_k": temperature * D("0.9995788"),
        "pressure_pa": pressure,
        "density_kg_per_m3": rho,
    }


def upper_86km(helium_number_density):
    """Reconstruct five-species 86-km initial state for one He transcription."""
    n = {**SPECIES_NUMBER_DENSITIES, "He": helium_number_density}
    total = sum(n.values(), D(0))
    weighted_molar_mass = sum((n[gas] * SPECIES_MOLAR_MASSES[gas] for gas in n), D(0))
    return {
        "helium_number_density_per_m3": helium_number_density,
        "total_number_density_per_m3": total,
        "pressure_pa": total * K_BOLTZ * T7,
        "density_kg_per_m3": weighted_molar_mass / N_AVOGADRO,
        "mean_molar_mass_kg_per_kmol": weighted_molar_mass / total,
    }


def table8_consistency():
    """Compare H=84.5-km geopotential text variants with geometric knot rule."""
    h = D("84500")
    z = R0 * h / (R0 - h)
    ratio = D("0.999641") + ((z - D("85500")) / D("500")) * (D("0.999579") - D("0.999641"))
    return z, ratio


def rows():
    """Produce a stable, inspectable row set of scientific values and deltas."""
    with localcontext() as ctx:
        ctx.prec = 75
        lower = lower_86km()
        upper10 = upper_86km(D("7.5817e10"))
        upper14 = upper_86km(D("7.58173e14"))
        z84500, interpolated84500 = table8_consistency()
        data = []

        def add(case, metric, val, units):
            data.append((case, metric, format(val, ".45E"), units))

        for metric, value in lower.items():
            units = "m" if metric.endswith("_altitude_m") else "K" if metric.endswith("_k") else "Pa" if metric.endswith("_pa") else "kg/m3"
            add("A1_lower", metric, value, units)

        for label, upper in (("A2_Table9_He_e10_text", upper10), ("A2_Table14_He_e14", upper14)):
            for metric, value in upper.items():
                units = "m^-3" if "number_density" in metric else "Pa" if metric.endswith("_pa") else "kg/m3" if metric.endswith("_kg_per_m3") else "kg/kmol"
                add(label, metric, value, units)
            add(label, "pressure_delta_from_A1_pa", upper["pressure_pa"]-lower["pressure_pa"], "Pa")
            add(label, "pressure_fractional_delta_from_A1", upper["pressure_pa"]/lower["pressure_pa"]-1, "dimensionless")
            add(label, "density_fractional_delta_from_A1", upper["density_kg_per_m3"]/lower["density_kg_per_m3"]-1, "dimensionless")
            add(label, "mean_mass_delta_from_printed_table14", upper["mean_molar_mass_kg_per_kmol"]-D("28.95221"), "kg/kmol")
            add(label, "density_delta_from_printed_table14", upper["density_kg_per_m3"]-D("6.95788e-6"), "kg/m3")

        add("Table8_H84500", "exact_geometric_altitude_m", z84500, "m")
        add("Table8_H84500", "proposed_linear_geometric_ratio", interpolated84500, "dimensionless")
        add("Table8_H84500", "ratio_text_variant_999679", D("0.999679"), "dimensionless")
        add("Table8_H84500", "ratio_text_variant_999629", D("0.999629"), "dimensionless")
        add("Table8_H84500", "delta_variant_999679_minus_linear", D("0.999679")-interpolated84500, "dimensionless")
        add("Table8_H84500", "delta_variant_999629_minus_linear", D("0.999629")-interpolated84500, "dimensionless")
        return data


def report():
    stream=StringIO(newline="")
    writer=csv.writer(stream,lineterminator="\n")
    writer.writerow(("scenario", "metric", "value_decimal", "units"))
    writer.writerows(rows())
    return stream.getvalue()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--verify",action="store_true",help="compare byte-for-byte against committed CSV")
    mode.add_argument("--write",action="store_true",help="explicitly regenerate CSV")
    args=parser.parse_args()
    csvfile=Path(__file__).with_name("crosscheck_results.csv")
    result=report()
    if args.verify:
        if not csvfile.is_file() or csvfile.read_bytes()!=result.encode("utf-8"):
            raise SystemExit("FAIL: crosscheck_results.csv differs from recomputed values")
        print(f"PASS: {len(rows())} exact-decimal cross-check rows; CSV reproduced byte-for-byte")
    else:
        csvfile.write_bytes(result.encode("utf-8"))
        print(f"PASS: generated {len(rows())} exact-decimal cross-check rows")

    with localcontext() as ctx:
        ctx.prec=75
        lo=lower_86km()
        low=upper_86km(D("7.5817e10"))
        up=upper_86km(D("7.58173e14"))
        print("SOURCE FLAG: helium Table 9 searchable exponent e10 conflicts with Table 14 e14")
        print("SOURCE FLAG: H=84500m geopotential Table 8 variants 0.999679 vs 0.999629 remain unverified visually")
        print("Table 14 helium e14 gives mean M (kg/kmol):", f"{up['mean_molar_mass_kg_per_kmol']:.12f}")
        print("Table 14 helium e14 gives density (kg/m3):", f"{up['density_kg_per_m3']:.15g}")
        print("Table 14 e14 upper pressure vs lower relative (ppm):", f"{(up['pressure_pa']/lo['pressure_pa']-1)*D(1000000):.9f}")
        print("Table 14 e14 upper density vs lower relative (ppm):", f"{(up['density_kg_per_m3']/lo['density_kg_per_m3']-1)*D(1000000):.9f}")
        print("Table 9 e10 mean M (kg/kmol), discrepant:", f"{low['mean_molar_mass_kg_per_kmol']:.12f}")
        print("NOTE: source transcription, printed precision, and normative A1/A2 ownership NOT accepted")

if __name__ == "__main__":
    main()
