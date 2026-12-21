#!/usr/bin/env python3
"""Bounded read-only A1-N4 V3 numerical-stage diagnostic, not acceptance.

Use the published 89-input convergence catalog and immutable threshold_fma C23
sources. Instrument temporary source COPIES after final output assignment;
require the original and traced executables to produce byte-identical stdout.
No production C files, old research, or public APIs are changed.
"""
from __future__ import annotations

from collections import defaultdict
from decimal import Decimal, localcontext
from fractions import Fraction
from pathlib import Path
import hashlib
import importlib.util
import os
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
BASE = HERE.parent
V3 = BASE / "EB5_2_A1_3_CORRECTED_EVALUATOR_V3"
CONVERGENCE = BASE / "EB5_2_A1_N4_ORACLE_CONVERGENCE_V1" / "run_convergence.py"

# Frozen code identities from the published research manifests.
CONVERGENCE_SHA256 = "b3a03fa1f720e8d027b9a12200122275e4aa2778abdc29653f92210886e63780"
V3_PINNED = {
    "evaluator_driver.c": "3d80b08941912d622775a5d16b467b3258cef9724a20ae84e13728387e1e23bf",
    "evaluator.h": "c8655758ec1a8d4cf2109eab221ea03b5eb01e605946b8e2f227a6b863b7dd5e",
    "threshold_fma/evaluator_float.c": "6510f8b590127dc1a7632ed40d3f01369eb3ba9e962a44562372b8e0dc76c99c",
    "threshold_fma/evaluator_double.c": "fc02e237a3e32dd116da22c461c5a943a779207b1a5c6604945f7dcf5c15d5bd",
    "threshold_fma/evaluator_long_double.c": "7d7f9943558cba8d8c280a9a1dbc3b7c7afbc755c3eefa4e4cc554cb0f9ba014",
}
FAMILIES = {"float": 24, "double": 53, "long_double": 64}
STAGES = ("base_temperature_k", "base_pressure_pa", "dh_m",
          "molecular_temperature_k", "weight_ratio", "pressure_pa",
          "density_kg_per_m3", "kinetic_temperature_k", "formal_speed_of_sound_m_per_s")
FINAL_STAGES = ("kinetic_temperature_k", "pressure_pa", "density_kg_per_m3",
                "formal_speed_of_sound_m_per_s")
CCS = ("gcc", "clang")
OPTS = ("O0", "O2")
HEIGHTS = (0, 11_000, 20_000, 32_000, 47_000, 51_000, 71_000)
LAPSES = ("-0.0065", "0", "0.001", "0.0028", "0", "-0.0028", "-0.002")
RATIOS = ("1.000000", "0.999996", "0.999989", "0.999971", "0.999941",
          "0.999909", "0.999870", "0.999829", "0.999786", "0.999741",
          "0.999694", "0.999641", "0.999579")
RADIUS = 6_356_766

if not __debug__:
    raise RuntimeError("Research assertions must not be disabled with Python -O")


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_sources() -> None:
    """Check pinned files, then all files in unchanged V3 source manifest."""
    if sha(CONVERGENCE) != CONVERGENCE_SHA256:
        raise RuntimeError("Published convergence runner fingerprint differs")
    for name, digest in V3_PINNED.items():
        if sha(V3 / name) != digest:
            raise RuntimeError(f"Pinned V3 research file changed: {name}")
    for line in (V3 / "SHA256SUMS").read_text(encoding="utf-8").splitlines():
        if line.strip():
            digest, name = line.split(maxsplit=1)
            if sha(V3 / name.lstrip("*")) != digest:
                raise RuntimeError(f"Historical V3 manifest mismatch: {name}")


def load_convergence():
    sys.dont_write_bytecode = True
    spec = importlib.util.spec_from_file_location("a1_n4_immutable_convergence", CONVERGENCE)
    if spec is None or spec.loader is None:
        raise RuntimeError("Cannot load published convergence runner")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def exact_hex(z: Fraction) -> str:
    """Represent exact binary rational in the C driver's accepted hex syntax."""
    if z < 0:
        return "-" + exact_hex(-z)
    if z == 0:
        return "0x0p+0"
    if z.denominator & (z.denominator - 1):
        raise ValueError("Native input is not dyadic")
    n = z.numerator
    exponent = -(z.denominator.bit_length() - 1)
    while n % 2 == 0:
        n //= 2
        exponent += 1
    return f"0x{n:x}p{exponent:+d}"


def parse_hex(value: str, convergence) -> Fraction:
    """Preserve x87 precision and allow negative local altitude offsets."""
    if value.startswith("-"):
        return -convergence.fraction_from_hex(value[1:])
    if value.startswith("+"):
        value = value[1:]
    return convergence.fraction_from_hex(value)


def instrument(original: str, family: str) -> str:
    """Append a trace AFTER the immutable evaluator's result assignment."""
    if family not in FAMILIES:
        raise ValueError("Unsupported native family")
    anchor = "    *out_sample = result;\n    return A13_STATUS_SUCCESS;"
    if original.count(anchor) != 1 or original.count('#include "evaluator.h"') != 1:
        raise RuntimeError(f"Unexpected V3 source shape: {family}")
    fmt = "%La" if family == "long_double" else "%a"
    # stderr contains just one machine-readable record for each valid request.
    specifiers = "\\t".join([fmt, "%zu", *([fmt] * len(STAGES))])
    args = ["geometric_altitude_m", "selected_layer", *STAGES]
    if family == "float":
        args = [f"(double){x}" if i != 1 else x for i, x in enumerate(args)]
    payload = (f'    fprintf(stderr, "TRACE\\t{family}\\t{specifiers}\\n",\n'
               + "        " + ",\n        ".join(args) + ");\n")
    modified = original.replace('#include "evaluator.h"',
                                '#include "evaluator.h"\n#include <stdio.h>', 1)
    modified = modified.replace(anchor,
                                "    *out_sample = result;\n" + payload +
                                "    return A13_STATUS_SUCCESS;", 1)
    if modified.count("TRACE\\t") != 1:
        raise AssertionError("Instrumentation count differs")
    return modified


def frac_decimal(value: Fraction) -> Decimal:
    return Decimal(value.numerator) / Decimal(value.denominator)


def reference_stages(z: Fraction, convergence) -> tuple[int, dict[str, Decimal]]:
    """220-digit expression of accepted nominal science, stage-by-stage.

    Independent of C native constants/rounding, but the same D01–D09 model,
    not an independent physical scientific model or interval certificate.
    """
    layer = convergence.exact_layer(z)
    with localcontext() as ctx:
        ctx.prec = 220
        zz = frac_decimal(z)
        re = Decimal(RADIUS)
        g = Decimal("9.80665") * Decimal("28.9644") / Decimal("8314.32")
        bt, bp = Decimal("288.15"), Decimal("101325")
        for i in range(layer):
            delta = Decimal(HEIGHTS[i + 1] - HEIGHTS[i])
            lapse = Decimal(LAPSES[i])
            next_t = bt + lapse * delta
            exponent = (-g / lapse) * (next_t / bt).ln() if lapse else -g * delta / bt
            bp *= exponent.exp()
            bt = next_t
        hb = HEIGHTS[layer]
        # Algebraically exact signed local geopotential displacement. Avoid
        # a second large-number subtraction in this high-precision reference.
        dh = ((re - Decimal(hb)) * zz - re * Decimal(hb)) / (re + zz)
        gradient = Decimal(LAPSES[layer])
        tm = bt + gradient * dh
        exponent = ((-g / gradient) * (tm / bt).ln() if gradient
                    else -g * dh / bt)
        pressure = bp * exponent.exp()
        ratio = Decimal(1)
        if z > 80_000:
            index = min(11, (int(z) - 80_000) // 500)
            alpha = (zz - Decimal(80_000 + index * 500)) / Decimal(500)
            q0, q1 = Decimal(RATIOS[index]), Decimal(RATIOS[index + 1])
            ratio = q0 + (q1 - q0) * alpha
        kinetic = tm * ratio
        density = pressure * Decimal("28.9644") / (Decimal("8314.32") * tm)
        sound = (Decimal("1.4") * Decimal("8314.32") * tm / Decimal("28.9644")).sqrt()
        stages = dict(zip(STAGES, (bt, bp, dh, tm, ratio, pressure,
                                   density, kinetic, sound), strict=True))
        _layer, published_220 = convergence.evaluate(z, 220)
        if _layer != layer:
            raise AssertionError("Published reference differs in layer ownership")
        for name, baseline in zip(FINAL_STAGES, published_220, strict=True):
            rel = abs(stages[name] - baseline) / baseline
            if rel > Decimal("1e-180"):
                raise AssertionError(f"High-precision reexpression disagrees: {name}, {rel}")
        return layer, stages


def run_command(argv: list[str], stdin: str | None = None) -> subprocess.CompletedProcess:
    env = {**os.environ, "LC_ALL": "C", "PYTHONDONTWRITEBYTECODE": "1"}
    result = subprocess.run(argv, input=stdin, capture_output=True, text=True,
                            timeout=120, env=env, check=False)
    if result.returncode:
        raise RuntimeError(f"Command failed {argv}: {result.returncode}\n"
                           f"STDOUT: {result.stdout[-1000:]}\nSTDERR: {result.stderr[-2000:]}")
    return result


def compile_variant(cc: str, opt: str, destination: Path,
                    copies: Path | None = None) -> None:
    root = copies if copies else V3 / "threshold_fma"
    flags = ("-std=c23", f"-{opt}", "-Wall", "-Wextra", "-Wpedantic",
             "-Werror", "-fno-fast-math", "-ffp-contract=off")
    files = [str(root / f"evaluator_{f}.c") for f in FAMILIES]
    run_command([cc, *flags, "-I", str(V3), str(V3 / "evaluator_driver.c"),
                 *files, "-lm", "-o", str(destination)])


def parse_trace(stderr: str, cases, convergence):
    rows = stderr.splitlines()
    if len(rows) != len(cases):
        raise AssertionError(f"Trace rows {len(rows)} != cases {len(cases)}")
    result = []
    for (family, z, _labels), row in zip(cases, rows, strict=True):
        parts = row.split("\t")
        if len(parts) != 4 + len(STAGES) or parts[:2] != ["TRACE", family]:
            raise AssertionError(f"Malformed trace: {row[:200]}")
        parsed_z = parse_hex(parts[2], convergence)
        if parsed_z != z:
            raise AssertionError("Instrumented driver changed native input")
        layer = int(parts[3])
        stages = {name: parse_hex(raw, convergence)
                  for name, raw in zip(STAGES, parts[4:], strict=True)}
        result.append((layer, stages))
    return result


def abs_error_ulp(actual: Fraction, ideal: Decimal, bits: int, convergence):
    with localcontext() as ctx:
        ctx.prec = 240
        abs_error = abs(frac_decimal(actual) - ideal)
        if not actual:  # zero local offsets do not have a useful binade scale
            return abs_error, None
        scale = Decimal(2) ** (convergence.floor_log2(abs(actual)) - bits + 1)
        return abs_error, abs_error / scale


def analyze_results(cases, rows: list[str], traces, cc: str, opt: str,
                    convergence, maxima: dict):
    if len(rows) != len(cases):
        raise AssertionError("Original evaluator returned incorrect row count")
    for (family, z, labels), original_row, (selected, stages) in zip(
            cases, rows, traces, strict=True):
        ideal_layer, ideals = reference_stages(z, convergence)
        if selected != ideal_layer:
            raise AssertionError(f"V3 selected wrong exact-input layer: {family}:{exact_hex(z)}")
        fields = original_row.split("\t")
        if len(fields) != 5 or fields[0] != "0":
            raise AssertionError(f"V3 unexpected output: {original_row}")
        for field, stage in zip(fields[1:], FINAL_STAGES, strict=True):
            if parse_hex(field, convergence) != stages[stage]:
                raise AssertionError(f"Trace/final-result inconsistency: {stage}")
        for name in STAGES:
            error, ulp = abs_error_ulp(stages[name], ideals[name], FAMILIES[family], convergence)
            key = (cc, opt, family, name)
            # ULP for positive stages; absolute metres for signed local dh.
            score = error if name == "dh_m" or ulp is None else ulp
            if key not in maxima or score > maxima[key][0]:
                maxima[key] = (score, error, ulp, exact_hex(z), labels)
        # Source-selection of exact previously observed overall error witnesses:
        if any(label.startswith("witness:") for label in labels.split(";")):
            parts = [f"WITNESS,{cc},{opt},{family},{exact_hex(z)},{selected}"]
            for name in ("base_pressure_pa", "dh_m", "molecular_temperature_k",
                         "weight_ratio", "pressure_pa", "density_kg_per_m3"):
                error, ulp = abs_error_ulp(stages[name], ideals[name], FAMILIES[family], convergence)
                parts.append(f"{name}={ulp:.6E}ULP" if ulp is not None
                             else f"{name}={error:.6E}ABS")
            print(",".join(parts))


def run() -> None:
    verify_sources()
    convergence = load_convergence()
    oracle = convergence.load_published_oracle()
    cases = convergence.target_cases(oracle)
    if len(cases) != 89:
        raise AssertionError("Published 89-case catalog changed")
    for family, z, _labels in cases:
        if parse_hex(exact_hex(z), convergence) != z or family not in FAMILIES:
            raise AssertionError("Exact input serialization error")
    input_text = "".join(f"{family}\t{exact_hex(z)}\n" for family, z, _ in cases)
    maxima: dict = {}
    print("===== A1-N4 V3 TARGETED STAGE ATTRIBUTION V1 =====")
    print("89 distinct exact-native inputs; original vs post-output temporary traces")
    print("Reference: accepted dry A1 D01-D09 at 220 working digits; no global bound")
    print("Native stage error: signed offsets use absolute error; other stages use ULP")
    with tempfile.TemporaryDirectory(prefix="bbtc_a1n4_v3_attribution_") as temp:
        temporary = Path(temp)
        copies = temporary / "instrumented"
        copies.mkdir()
        for family in FAMILIES:
            original = (V3 / "threshold_fma" / f"evaluator_{family}.c").read_text(encoding="utf-8")
            (copies / f"evaluator_{family}.c").write_text(instrument(original, family), encoding="utf-8")
        for cc in CCS:
            print(f"{cc}=" + run_command([cc, "--version"]).stdout.splitlines()[0])
            for opt in OPTS:
                baseline = temporary / f"{cc}_{opt}_original"
                traced = temporary / f"{cc}_{opt}_traced"
                compile_variant(cc, opt, baseline)
                compile_variant(cc, opt, traced, copies)
                run_command([str(baseline), "--selftest"])
                run_command([str(traced), "--selftest"])
                profile = run_command([str(baseline), "--profile"]).stdout
                if profile != run_command([str(traced), "--profile"]).stdout:
                    raise AssertionError("ABI profile changed with instrumentation")
                expected = "float,2,24,4\ndouble,2,53,8\nlong_double,2,64,16\n"
                if profile != expected:
                    raise AssertionError(f"Unsupported native ABI profile: {profile!r}")
                first = run_command([str(baseline)], input_text)
                second = run_command([str(traced)], input_text)
                if first.stdout.encode() != second.stdout.encode():
                    raise AssertionError(f"Instrumentation changed original outputs: {cc} -{opt}")
                traces = parse_trace(second.stderr, cases, convergence)
                analyze_results(cases, first.stdout.splitlines(), traces, cc, opt,
                                convergence, maxima)
                print(f"PASS: {cc} -{opt}: original stdout unchanged, 89 traces, exact layers")
    if len(maxima) != len(CCS) * len(OPTS) * len(FAMILIES) * len(STAGES):
        raise AssertionError("Incomplete stage/precision/compiler inventory")
    print("STAGE,compiler,opt,family,stage,score_kind,max_score,absolute_error_at_witness,witness_hex,labels")
    for key, (score, error, ulp, hex_input, labels) in sorted(maxima.items()):
        cc, opt, family, stage = key
        metric = "ABS_M" if stage == "dh_m" or ulp is None else "ULP"
        print(f"STAGE,{cc},{opt},{family},{stage},{metric},{score:.9E},"
              f"{error:.9E},{hex_input},{labels}")
    print("===== A1-N4 V3 TARGETED STAGE ATTRIBUTION PASS =====")
    print("NOTE: descriptive stage differences, not a causal decomposition, certified bound,")
    print("      new accepted numerical tolerance, or production BBTC integration.")


if __name__ == "__main__":
    run()
