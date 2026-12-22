#!/usr/bin/env python3
"""Compare new direct-A1 production sources with the frozen independent oracle.

The historical A1-N4 scripts and scientific oracle are verified before import.
The second-seed catalog is reused verbatim. This script compiles the *new*
production translation units; it never executes the V3 research evaluator.
"""
from __future__ import annotations

from decimal import Decimal, localcontext
import hashlib
import os
from pathlib import Path
import platform
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
CANDIDATES = HERE.parent
DENSE = CANDIDATES / "EB5_2_A1_N4_DENSE_ERROR_DISTRIBUTION_V1"
DENSE_SHA256 = "c0586a63d15272b05d616077a402c1fcb3d3037fac2f8efaaf6df126f35bfd7e"
CATALOG_SHA256 = "176a87355efd65d1764ad365bada760e8c4e815696873afe8a5136290f3e1edc"
LIMITS = {
    "float": (4, 16, 16, 4),
    "double": (4, 16, 8, 4),
    "long_double": (4, 16, 16, 4),
}
SOURCES = [
    ROOT / "include/bbtc/external_ballistics/ussa76_a1.h",
    ROOT / "src/external/ussa76_a1_exact_internal.h",
    ROOT / "src/external/ussa76_a1_family_impl.h",
    *(ROOT / f"src/external/ussa76_a1_{family}.c"
      for family in ("float", "double", "long_double")),
    HERE / "production_driver.c",
]


def run(argv: list[str], *, stdin: str | None = None) -> str:
    result = subprocess.run(
        argv, input=stdin, text=True, capture_output=True, check=False,
        timeout=240, env={**os.environ, "LC_ALL": "C", "PYTHONDONTWRITEBYTECODE": "1"},
    )
    if result.returncode != 0:
        raise RuntimeError(
            f"Command failed ({result.returncode}): {argv!r}\n"
            f"stderr: {result.stderr[-2_400:]}\nstdout: {result.stdout[-1_200:]}"
        )
    return result.stdout


def verified_catalog():
    if not __debug__:
        raise RuntimeError("Python optimization would disable research checks")
    path = DENSE / "run_dense_holdout.py"
    if hashlib.sha256(path.read_bytes()).hexdigest() != DENSE_SHA256:
        raise RuntimeError("Frozen dense holdout runner fingerprint differs")
    sys.path.insert(0, str(DENSE))
    import run_dense_holdout as dense

    dense.verify_research_inputs()
    model, pilot = dense.get_pilot()
    cases = dense.make_cases(model, pilot)
    if len(cases) != 5_994 or dense.catalog_sha256(cases) != CATALOG_SHA256:
        raise RuntimeError("Published second-seed catalog identity differs")

    with localcontext() as ctx:
        ctx.prec = 110
        answers = [model.reference(z) for _, _, _, z in cases]
    return pilot, cases, answers


def compile_driver(compiler: str, optimization: str, binary: Path) -> None:
    flags = ["-std=c23", f"-{optimization}", "-Wall", "-Wextra", "-Wpedantic",
             "-Werror", "-fno-fast-math", "-ffp-contract=off"]
    if compiler == "gcc":
        flags.extend(("-frounding-math", "-ftrapping-math", "-fexcess-precision=standard"))
    else:
        flags.append("-ffp-model=strict")
    print(f"PROFILE,{compiler},{optimization},flags={' '.join(flags)}", flush=True)
    run([compiler, *flags, "-I", str(ROOT / "include"),
         str(HERE / "production_driver.c"),
         *(str(path) for path in SOURCES if path.suffix == ".c"
           and path.name != "production_driver.c"),
         "-lm", "-o", str(binary)])


def compare(pilot, cases, answers, binary: Path, compiler: str,
            optimization: str) -> None:
    abi = run([str(binary), "--profile"]).strip()
    if abi != "PROFILE,2,24,53,64,4,8,16":
        raise RuntimeError(f"Unsupported ABI profile: {abi}")
    requests = "".join(f"{family}\t{hexx}\n" for family, _, hexx, _ in cases)
    rows = run([str(binary)], stdin=requests).splitlines()
    if len(rows) != len(cases):
        raise RuntimeError(f"Response count {len(rows)} != {len(cases)}")

    maxima = {(family, index): (Decimal(0), Decimal(0), "")
              for family in pilot.FAMILIES for index in range(4)}
    failures = []
    with localcontext() as ctx:
        ctx.prec = 110
        for (family, tag, hexx, native_input), (_, ideal), row in zip(
            cases, answers, rows, strict=True
        ):
            fields = row.split("\t")
            if len(fields) != 6 or fields[0] != "0":
                raise RuntimeError(f"Production status/output failure: {family} {hexx}: {row}")
            if pilot.from_hex(fields[1]) != native_input:
                raise RuntimeError(f"Native input changed during C parsing: {family} {hexx}")
            precision, _size = pilot.FAMILIES[family]
            for index, value in enumerate(fields[2:]):
                native = pilot.from_hex(value)
                if native <= 0:
                    raise RuntimeError(f"Nonpositive production output: {family} {hexx}: {value}")
                observed = pilot.decimal_value(native)
                absolute = abs(observed - ideal[index])
                relative = absolute / ideal[index]
                ulp = absolute / pilot.decimal_value(
                    pilot.twice_power(pilot.binary_exponent(native) - (precision - 1))
                )
                key = (family, index)
                maximum, maximum_relative, witness = maxima[key]
                if ulp > maximum:
                    maximum, witness = ulp, f"{tag}:{hexx}"
                maxima[key] = (maximum, max(maximum_relative, relative), witness)
                if ulp > LIMITS[family][index]:
                    failures.append((family, index, ulp, hexx))

    for (family, index), (maximum, relative, witness) in sorted(maxima.items()):
        print(f"RESULT,{compiler},{optimization},{family},{index},"
              f"max_ulp={maximum:.7f},max_relative={relative:.5E},"
              f"ceiling={LIMITS[family][index]},witness={witness}")
    if failures:
        for family, index, ulp, hexx in failures[:20]:
            print(f"EXCEED,{compiler},{optimization},{family},{index},{ulp:.7f},{hexx}")
        raise RuntimeError(f"{len(failures)} observations exceed accepted regression ceilings")
    print(f"PASS: {compiler} -{optimization}: {len(cases)} native production requests, "
          "four outputs against independent ideal", flush=True)


def main() -> None:
    pilot, cases, answers = verified_catalog()
    print("===== A1-N5 PRODUCTION SECOND-SEED REGRESSION =====", flush=True)
    print(f"catalog_sha256={CATALOG_SHA256}; native_cases={len(cases)}", flush=True)
    print(f"host={platform.platform()}; libc={platform.libc_ver()!r}", flush=True)
    for path in SOURCES:
        print(f"SOURCE,{path.relative_to(ROOT)},{hashlib.sha256(path.read_bytes()).hexdigest()}")

    with tempfile.TemporaryDirectory(prefix="bbtc_a1_n5_production_") as directory:
        for compiler in ("gcc", "clang"):
            print(f"compiler={run([compiler, '--version']).splitlines()[0]}", flush=True)
            for optimization in ("O0", "O2"):
                binary = Path(directory) / f"a1_{compiler}_{optimization}"
                compile_driver(compiler, optimization, binary)
                compare(pilot, cases, answers, binary, compiler, optimization)
    print("===== A1-N5 PRODUCTION REGRESSION PASS =====")
    print("NOTE: finite regression ceilings, not proven global numerical bounds")


if __name__ == "__main__":
    main()
