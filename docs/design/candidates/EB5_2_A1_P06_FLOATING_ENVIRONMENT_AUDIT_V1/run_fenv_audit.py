#!/usr/bin/env python3
"""Read-only, bounded P06 compiler/rounding audit of the V3 A1 candidate.

No existing BBTC source, research report, design contract, or public API is
modified. All C23 executable files are created in a TemporaryDirectory.
The 89 native inputs are reused without modification from a pinned research
catalog; this audit does not generate a new numerical holdout.
"""
from __future__ import annotations

from decimal import Decimal, localcontext
from fractions import Fraction
from pathlib import Path
import hashlib
import importlib.util
import os
import platform
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
BASE = HERE.parent
V3 = BASE / "EB5_2_A1_3_CORRECTED_EVALUATOR_V3"
CONVERGENCE = BASE / "EB5_2_A1_N4_ORACLE_CONVERGENCE_V1" / "run_convergence.py"
CONVERGENCE_SHA = "b3a03fa1f720e8d027b9a12200122275e4aa2778abdc29653f92210886e63780"
V3_PINS = {
    "evaluator_driver.c": "3d80b08941912d622775a5d16b467b3258cef9724a20ae84e13728387e1e23bf",
    "evaluator.h": "c8655758ec1a8d4cf2109eab221ea03b5eb01e605946b8e2f227a6b863b7dd5e",
    "threshold_fma/evaluator_float.c": "6510f8b590127dc1a7632ed40d3f01369eb3ba9e962a44562372b8e0dc76c99c",
    "threshold_fma/evaluator_double.c": "fc02e237a3e32dd116da22c461c5a943a779207b1a5c6604945f7dcf5c15d5bd",
    "threshold_fma/evaluator_long_double.c": "7d7f9943558cba8d8c280a9a1dbc3b7c7afbc755c3eefa4e4cc554cb0f9ba014",
}
COMPILERS = ("gcc", "clang")
OPTIMIZATIONS = ("O0", "O2")
FAMILIES = ("float", "double", "long_double")
OUTPUTS = ("T_kinetic_K", "p_Pa", "rho_kg_m3", "a_formal_m_s")
SCREEN = {"float": (4, 16, 16, 4), "double": (4, 16, 8, 4),
          "long_double": (4, 16, 16, 4)}
EXPECTED_PROFILE = "float,2,24,4\ndouble,2,53,8\nlong_double,2,64,16\n"

if not __debug__:
    raise RuntimeError("Scientific verification must not use Python -O")


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_sources() -> None:
    """Fail rather than accidentally audit a modified historical evaluator."""
    if sha(CONVERGENCE) != CONVERGENCE_SHA:
        raise RuntimeError("Published 89-input catalog changed")
    for name, digest in V3_PINS.items():
        if sha(V3 / name) != digest:
            raise RuntimeError(f"V3 source changed: {name}")
    for line in (V3 / "SHA256SUMS").read_text(encoding="utf-8").splitlines():
        if line.strip():
            digest, name = line.split(maxsplit=1)
            if sha(V3 / name.lstrip("*")) != digest:
                raise RuntimeError(f"Historical V3 checksum mismatch: {name}")


def load_convergence():
    sys.dont_write_bytecode = True
    spec = importlib.util.spec_from_file_location("a1_p06_pinned_convergence", CONVERGENCE)
    if spec is None or spec.loader is None:
        raise RuntimeError("Unable to load published convergence catalog")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def run_command(argv: list[str], *, stdin: str | None = None) -> str:
    environment = {**os.environ, "LC_ALL": "C", "PYTHONDONTWRITEBYTECODE": "1"}
    result = subprocess.run(argv, input=stdin, capture_output=True, text=True,
                            check=False, env=environment, timeout=120)
    if result.returncode != 0:
        raise RuntimeError(f"command failed status={result.returncode}: {argv!r}\n"
                           f"stderr: {result.stderr[-2400:]}\nstdout: {result.stdout[-1200:]}")
    return result.stdout


def flags(cc: str, opt: str, *, strict: bool) -> list[str]:
    if cc not in COMPILERS or opt not in OPTIMIZATIONS:
        raise ValueError("Unknown compiler or optimization")
    result = ["-std=c23", f"-{opt}", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
              "-fno-fast-math", "-ffp-contract=off"]
    if strict:
        if cc == "gcc":
            result += ["-frounding-math", "-ftrapping-math", "-fexcess-precision=standard"]
        else:
            result += ["-ffp-model=strict"]
    return result


def build_v3(cc: str, opt: str, *, strict: bool, destination: Path) -> None:
    files = [str(V3 / "evaluator_driver.c")]
    files += [str(V3 / "threshold_fma" / f"evaluator_{fam}.c") for fam in FAMILIES]
    run_command([cc, *flags(cc, opt, strict=strict), "-I", str(V3),
                 *files, "-lm", "-o", str(destination)])


def check_v3(executable: Path, inputs: str, case_count: int) -> list[str]:
    run_command([str(executable), "--selftest"])
    if run_command([str(executable), "--profile"]) != EXPECTED_PROFILE:
        raise RuntimeError("Unsupported native ABI profile")
    records = run_command([str(executable)], stdin=inputs).splitlines()
    if len(records) != case_count:
        raise RuntimeError("Original C23 evaluator output inventory changed")
    if any(len(row.split("\t")) != 5 or not row.startswith("0\t") for row in records):
        raise RuntimeError("Unexpected evaluator status/output")
    return records


def verify_strict_outputs(records, cases, convergence) -> Decimal:
    """Screen the strict profile against the known nominal oracle, not V3."""
    maximum = Decimal(0)
    with localcontext() as ctx:
        ctx.prec = 240
        for (_family, z, _labels), record in zip(cases, records, strict=True):
            family = _family
            _layer, oracle_outputs = convergence.evaluate(z, 220)
            fields = record.split("\t")[1:]
            bits = convergence.FAMILIES[family]
            for index, (field, oracle) in enumerate(zip(fields, oracle_outputs, strict=True)):
                observed_fraction = convergence.fraction_from_hex(field)
                if observed_fraction <= 0:
                    raise RuntimeError(f"Nonpositive result: {family}, {field}")
                observed = Decimal(observed_fraction.numerator) / Decimal(observed_fraction.denominator)
                scale = Decimal(2) ** (convergence.floor_log2(observed_fraction) - bits + 1)
                ulp = abs(observed - oracle) / scale
                maximum = max(maximum, ulp)
                if ulp > SCREEN[family][index]:
                    raise RuntimeError(f"Provisional screening exceeded for strict profile "
                                       f"{family}/{OUTPUTS[index]} at {z}: {ulp} ULP")
    return maximum


def run() -> None:
    verify_sources()
    convergence = load_convergence()
    published = convergence.load_published_oracle()
    cases = convergence.target_cases(published)
    if len(cases) != 89:
        raise RuntimeError("Expected exact frozen 89-input catalog")
    # Use the exact dyadic serializer already frozen in the published pilot.
    def as_hex(z: Fraction) -> str:
        if not z:
            return "0x0p+0"
        exponent = -(z.denominator.bit_length() - 1)
        numerator = z.numerator
        while numerator % 2 == 0:
            numerator //= 2
            exponent += 1
        return f"0x{numerator:x}p{exponent:+d}"
    inputs = "".join(f"{family}\t{as_hex(z)}\n" for family, z, _ in cases)
    print("===== A1 P06 BOUNDED COMPILER/FENV AUDIT V1 =====")
    print(f"platform={platform.system()} {platform.machine()}, python={platform.python_version()}, "
          f"libc={platform.libc_ver()!r}")
    print("baseline flags: -fno-fast-math -ffp-contract=off")
    print("strict GCC: -frounding-math -ftrapping-math -fexcess-precision=standard")
    print("strict Clang: -ffp-model=strict")
    print("same frozen native catalog: 89 cases; test-local standard midpoint probes")
    print("NOTE: experimental V3 checks FE_TONEAREST in driver at entry, NOT at every evaluator call")

    with tempfile.TemporaryDirectory(prefix="bbtc_a1_p06_fenv_") as tmp:
        temp = Path(tmp)
        for cc in COMPILERS:
            print(f"{cc}=" + run_command([cc, "--version"]).splitlines()[0])
            for opt in OPTIMIZATIONS:
                probe = temp / f"{cc}_{opt}_probe"
                run_command([cc, *flags(cc, opt, strict=True), str(HERE / "fenv_probe.c"),
                             "-lm", "-o", str(probe)])
                probe_lines = run_command([str(probe)]).splitlines()
                if len(probe_lines) != 7 or not probe_lines[0].startswith("PROFILE,"):
                    raise RuntimeError("Malformed dynamic rounding probe output")
                modes = [line.split(",")[2] for line in probe_lines if line.startswith("PASS,mode,")]
                if modes != ["nearest", "upward", "downward", "towardzero"]:
                    raise RuntimeError("Dynamic rounding mode inventory incomplete")
                baseline = temp / f"{cc}_{opt}_baseline"
                strict = temp / f"{cc}_{opt}_strict"
                build_v3(cc, opt, strict=False, destination=baseline)
                build_v3(cc, opt, strict=True, destination=strict)
                initial_records = check_v3(baseline, inputs, len(cases))
                strict_records = check_v3(strict, inputs, len(cases))
                differences = sum(a != b for a, b in zip(initial_records, strict_records, strict=True))
                largest = verify_strict_outputs(strict_records, cases, convergence)
                print(f"PASS: {cc} -{opt} midpoint arithmetic: four modes, three native families")
                print(f"RESULT,{cc},{opt},native_cases={len(cases)},"
                      f"strict_vs_baseline_differing_requests={differences},"
                      f"max_strict_output_ulp={largest:.6f},provisional_exceedances=0")
                if differences:
                    print(f"REVIEW: {cc} -{opt}: nearest-even strict flags alter sampled V3 outputs; "
                          "require explicit A1-N5 evaluation of any difference")
    print("===== A1 P06 BOUNDED FENV RESEARCH AUDIT PASS =====")
    print("GAP: GCC does not implement FENV_ACCESS pragma; compiler flags matter")
    print("GAP: per-evaluation FE_TONEAREST guard, fenv policy and public statuses remain production work")
    print("NOTE: sampled/conditional evidence, not an accepted production profile or global libm guarantee")


if __name__ == "__main__":
    run()
