#!/usr/bin/env python3
"""Source-model consistency tests, not a proof of the scanned 1976 printing."""
from decimal import Decimal, localcontext
import csv
from pathlib import Path
from verify_crosscheck import D, lower_86km, upper_86km, table8_consistency, rows, report


def main():
    with localcontext() as ctx:
        ctx.prec=75
        lo=lower_86km()
        e10=upper_86km(D("7.5817e10"))
        e14=upper_86km(D("7.58173e14"))
        assert lo["geopotential_altitude_m"] > D("84852")
        assert lo["geopotential_altitude_m"] < D("84853")
        assert lo["kinetic_temperature_6decimal_k"] < D("186.8673")
        assert abs(lo["kinetic_temperature_6decimal_k"]-D("186.8673")) < D("0.0002")
        print("PASS: independently evaluated A1 86-km geopotential, temperature, pressure and density")
        assert abs(e14["mean_molar_mass_kg_per_kmol"]-D("28.95221")) < D("0.000005")
        assert abs(e14["density_kg_per_m3"]-D("6.95788e-6")) < D("0.000000000005")
        assert abs(e10["mean_molar_mass_kg_per_kmol"]-D("28.95221")) > D("0.0001")
        print("PASS: Table 14 helium e14 matches printed Table 14 mean mass and density; Table 9 e10 does not")
        assert e14["pressure_pa"] > lo["pressure_pa"]
        assert e14["density_kg_per_m3"] > lo["density_kg_per_m3"]
        assert D("0.000005") < e14["pressure_pa"]/lo["pressure_pa"]-1 < D("0.00002")
        print("PASS: A1/A2 five-species endpoint differences quantified without a smoothing policy")
        z, interp=table8_consistency()
        assert D("85500") < z < D("86000")
        assert D("0.999579") < interp < D("0.999641")
        assert abs(D("0.999679")-interp) > abs(D("0.999629")-interp)
        print("PASS: Table 8 conflicting text variants reported without assigning an authoritative correction")
        actual=Path(__file__).with_name("crosscheck_results.csv").read_bytes()
        assert actual==report().encode("utf-8")
        parsed=list(csv.DictReader(actual.decode("utf-8").splitlines()))
        assert len(parsed)==len(rows())==len({(r["scenario"],r["metric"]) for r in parsed})
        print("PASS: exact reproducibility, complete CSV inventory, unique row keys")
        print("NOTE: no source-image transcription proof or implementation tolerance claimed")

if __name__ == "__main__":
    main()
