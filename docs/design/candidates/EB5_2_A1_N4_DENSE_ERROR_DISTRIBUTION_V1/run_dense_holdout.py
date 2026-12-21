#!/usr/bin/env python3
"""A1-N4 research: independent second-seed holdout and per-layer error audit.

Scientific scope
----------------
This probe studies the four outputs of the unchanged BBTC A1.3 V3 research
candidate against the independently written, 110-decimal-digit A1-N4 oracle.
It reuses the *published and fingerprint-checked* first pilot's exact input
quantization, C hexadecimal serialization and scientific oracle; no V3
Python answers or historical stress numerical results are imported.

The new input seed, edge-neighborhood sweep and distribution reporting are
separate from Pilot V1. Random test points exclude the entire Pilot V1
catalog and prior 9,300-vector stress inputs. Deliberate boundary regression
cases may overlap; the report labels them honestly.

All files read from BBTC are immutable inputs. Compilers write executables
only to a disposable TemporaryDirectory. This program does not edit any
repository file, create CSVs, commit, push, or define numerical tolerances.

Correctness and limitations
---------------------------
- Each native binary input is preserved as an exact Fraction, even for x87
  long double. C receives exact hexadecimal text and returns native hex.
- The reference is the accepted dry USSA76 mathematical model D01-D09;
  no projectile solver or physical weather extrapolation is involved.
- ULP is measured relative to the *observed output's binade*; p95 and p99
  are nearest-rank empirical percentiles, not confidence intervals.
- The 110-digit Decimal oracle is not an interval-arithmetic certificate.
- Existing V3 limits are only warning thresholds, never acceptance criteria.
- This test uses the V3 candidate, not a new production BBTC implementation.
"""
from __future__ import annotations

from collections import defaultdict
from decimal import Decimal, localcontext
from fractions import Fraction
from pathlib import Path
import hashlib
import os
import platform
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
PILOT = HERE.parent / "EB5_2_A1_N4_INDEPENDENT_HOLDOUT_PILOT_V1"
V3 = HERE.parent / "EB5_2_A1_3_CORRECTED_EVALUATOR_V3"
POLICY = HERE.parent / "EB5_2_A1_N3_INITIAL_PLATFORM_SUPPORT_POLICY_ACCEPTED_V1.md"

# The source identities are the published, immutable research versions.
IMMUTABLE_SHA256 = {
    PILOT / "independent_model.py": "b3dad2b2d15f6ef2480a031a8f6efe928883f9748561b00a9d1af064fe4f7983",
    PILOT / "run_holdout.py": "705bc3da5e973f791120a4ebf8c9d84a592c2aa610d707c0a62fe149d05704a5",
    POLICY: "1f244a4f61442a42a66a0da0d2f0d48bfd4ac3690a02e80bb310852caddbe15d",
}
SEED = b"BMAGS-A1-N4-DENSE-HOLDOUT-V1-SECOND-SEED-2026-12-21"
FRESH_PER_BAND = 192
NEAR_PER_TRANSITION = 24
NEIGHBOR_OFFSETS = (-128, -64, -32, -16, -8, -4, -2, -1,
                     0, 1, 2, 4, 8, 16, 32, 64, 128)
BOUNDARIES = (11_000, 20_000, 32_000, 47_000, 51_000, 71_000)
COMPILERS = ("gcc", "clang")
OPTIMIZATIONS = ("O0", "O2")
QUANTITIES = ("T_kinetic_K", "p_Pa", "rho_kg_m3", "a_formal_m_s")

if not __debug__:
    raise RuntimeError("Scientific verification must not use Python -O")


def verify_research_inputs() -> None:
    """Check historical source identities before importing *any* pilot module.

    The policy hash is the project-owner-approved record, not the old draft.
    Source checking makes accidental changes a fatal error rather than a
    misleading comparison between two different scientific experiments.
    """
    for path, sha in IMMUTABLE_SHA256.items():
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != sha:
            raise RuntimeError(f"Immutable research source differs: {path}")
    manifest = V3 / "SHA256SUMS"
    if not manifest.is_file():
        raise RuntimeError("V3 source manifest unavailable")
    for line in manifest.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        sha, name = line.split(maxsplit=1)
        source = V3 / name.lstrip("*")
        if not source.is_file() or hashlib.sha256(source.read_bytes()).hexdigest() != sha:
            raise RuntimeError(f"V3 source differs from accepted research fingerprint: {source}")


def get_pilot():
    """Load the independently defined pilot oracle and exact-binade utilities.

    The two files are verified before import. The pilot's runner is imported
    only as a utility module and its main() is never invoked. No historical
    V3 numerical reference values enter this study.
    """
    if str(PILOT) not in sys.path:
        sys.path.insert(0, str(PILOT))
    import independent_model as model  # noqa: PLC0415 - deliberate local import
    import run_holdout as pilot  # noqa: PLC0415
    return model, pilot


def draw_fraction(*parts: object) -> Fraction:
    """Return an open-interval [0,1] rational from a second SHA-256 seed."""
    data = SEED + b"|" + "|".join(map(str, parts)).encode("ascii")
    number = int.from_bytes(hashlib.sha256(data).digest(), "big")
    return Fraction(number + 1, (1 << 256) + 2)


def make_cases(model, pilot):
    """Create fresh stratified inputs and exhaustive named edge sweeps.

    There are eight geometric bands: [0, six exact layer transitions, 80km,
    86km]. Fresh samples are drawn from a new seed, rounded to each target
    native family using an exact integer ties-to-even algorithm and rejected
    if they appeared in either previously published input catalog.

    Targeted sweeps deliberately revisit model transitions and the 13
    geometric mass-ratio knots. Their known inputs are called "regression",
    not independent randomized holdouts. All cases are unique within family.
    """
    historical = pilot.prior_native_inputs()
    prior_pilot = {(f, z) for f, _tag, _hex, z in pilot.make_cases(historical)}
    excluded = historical | prior_pilot
    cut_values = [Fraction(model.RADIUS_M * h, model.RADIUS_M - h) for h in BOUNDARIES]
    bands = [Fraction(0), *cut_values, Fraction(80_000), Fraction(86_000)]
    cases: list[tuple[str, str, str, Fraction]] = []

    for family, (precision, _size) in pilot.FAMILIES.items():
        included: set[tuple[str, Fraction]] = set()

        def add(label: str, z: Fraction) -> bool:
            if not (0 <= z <= 86_000) or (family, z) in included:
                return False
            if pilot.from_hex(pilot.exact_native_hex(z)) != z:
                raise AssertionError("C binary hexadecimal representation lost precision")
            included.add((family, z))
            cases.append((family, label, pilot.exact_native_hex(z), z))
            return True

        for z in (0, 1, 10_000, 80_000, 86_000):
            add("regression_domain", Fraction(z))
        for h in BOUNDARIES:
            cutoff = pilot.cutoff_above(h, precision)
            for offset in NEIGHBOR_OFFSETS:
                add("regression_layer_cut", pilot.neighbor(cutoff, precision, offset))
        for i in range(13):
            center = Fraction(80_000 + 500 * i)
            for offset in NEIGHBOR_OFFSETS:
                add("regression_mass_knot", pilot.neighbor(center, precision, offset))

        # Distinct from the symmetric fixed offsets above: new seeded,
        # deterministic samples within ~128 ULP of each layer transition.
        for h in BOUNDARIES:
            cutoff = pilot.cutoff_above(h, precision)
            for sample in range(NEAR_PER_TRANSITION):
                for attempt in range(1_024):
                    r = draw_fraction("near", family, h, sample, attempt)
                    offset = int(r * 257) - 128
                    z = pilot.neighbor(cutoff, precision, offset)
                    if (family, z) not in excluded and add("new_near_cut", z):
                        break
                else:
                    raise RuntimeError(f"Unable to sample fresh near-cut input: {family} {h}")

        for band in range(8):
            low, high = bands[band:band + 2]
            for sample in range(FRESH_PER_BAND):
                for attempt in range(1_024):
                    u = draw_fraction("band", family, band, sample, attempt)
                    z = pilot.round_to_native(low + (high - low) * u, precision)
                    if low < z < high and (family, z) not in excluded and (family, z) not in included:
                        add("new_stratified", z)
                        break
                else:
                    raise RuntimeError(f"Unable to draw fresh interior input: {family}, band={band}")

        assert sum(f == family and tag == "new_stratified" for f, tag, _, _ in cases) == 8 * FRESH_PER_BAND
        assert sum(f == family and tag == "new_near_cut" for f, tag, _, _ in cases) == 6 * NEAR_PER_TRANSITION
        assert all((f, z) not in excluded for f, tag, _, z in cases
                   if f == family and tag.startswith("new_"))

    if len(set((fam, z) for fam, _, _, z in cases)) != len(cases):
        raise AssertionError("Duplicate represented native input")
    return cases


def catalog_sha256(cases) -> str:
    """Fingerprint the ordered exact-native inputs and research labels."""
    return hashlib.sha256("".join(f"{f}|{tag}|{h}\n" for f, tag, h, _ in cases)
                          .encode("ascii")).hexdigest()


def percentile_nearest_rank(values: list[Decimal], percentile: int) -> Decimal:
    """Empirical nearest-rank percentile; no interpolation or statistical CI."""
    if not values or not 0 < percentile <= 100:
        raise ValueError("Percentile requires nonempty values and q in [1,100]")
    index = (percentile * len(values) + 99) // 100 - 1
    return sorted(values)[index]


def command(argv: list[str], *, stdin: str | None = None) -> str:
    """Run a compiler or V3 executable without shell or repository writes."""
    env = {**os.environ, "LC_ALL": "C", "PYTHONDONTWRITEBYTECODE": "1"}
    result = subprocess.run(argv, input=stdin, capture_output=True,
                            text=True, check=False, env=env, timeout=180)
    if result.returncode != 0:
        raise RuntimeError(f"Command failed: {argv!r} (status {result.returncode})\n"
                           f"stderr: {result.stderr[-2400:]}\nstdout: {result.stdout[-1200:]}")
    return result.stdout


def record_stat(stats: dict, key: tuple, ulp: Decimal, relative: Decimal,
                tag: str, hexx: str, screen: int) -> None:
    """Accumulate empirical ULP samples and independently track max case."""
    data = stats.setdefault(key, {"ulp": [], "max_ulp": Decimal(0),
                                  "max_rel": Decimal(0), "screen": 0,
                                  "worst": ("", "")})
    data["ulp"].append(ulp)
    data["max_rel"] = max(data["max_rel"], relative)
    data["screen"] += int(ulp > screen)
    if ulp > data["max_ulp"]:
        data["max_ulp"] = ulp
        data["worst"] = (tag, hexx)


def run_one(pilot, cases, answers, compiler: str, optimization: str,
            temporary: Path, overall: dict, layers: dict) -> None:
    """Compile original V3, recheck ABI/selftest, score all four outputs.

    The V3 driver returns status then four C-native hexadecimal values. Each
    response is evaluated against the independently computed ideal outputs
    for the *same exact represented input*. No numerical results from an
    earlier CSV or compiler are reused as expected answers.
    """
    binary = temporary / f"dense_{compiler}_{optimization}"
    flags = ["-std=c23", f"-{optimization}", "-Wall", "-Wextra", "-Wpedantic",
             "-Werror", "-fno-fast-math", "-ffp-contract=off"]
    command([compiler, *flags, "-I", str(V3), str(V3 / "evaluator_driver.c"),
             *(str(V3 / "threshold_fma" / f"evaluator_{f}.c") for f in pilot.FAMILIES),
             "-lm", "-o", str(binary)])
    command([str(binary), "--selftest"])
    pilot.profile(str(binary))
    requested = "".join(f"{fam}\t{hexx}\n" for fam, _tag, hexx, _ in cases)
    rows = command([str(binary)], stdin=requested).splitlines()
    if len(rows) != len(cases):
        raise RuntimeError(f"V3 result count: received {len(rows)}, expected {len(cases)}")

    with localcontext() as ctx:
        ctx.prec = 110
        for item, row in zip(cases, rows, strict=True):
            family, tag, hexx, _z = item
            fields = row.split("\t")
            if len(fields) != 5 or fields[0] != "0":
                raise RuntimeError(f"V3 reported failure: {family} {hexx} {row}")
            precision, _size = pilot.FAMILIES[family]
            layer, ideal = answers[family, hexx]
            for index, result in enumerate(fields[1:]):
                native = pilot.from_hex(result)
                if not native > 0:
                    raise RuntimeError(f"Nonpositive or invalid output: {family} {hexx} {result}")
                observed = pilot.decimal_value(native)
                absolute = abs(observed - ideal[index])
                relative = absolute / ideal[index]
                ulp = absolute / pilot.decimal_value(
                    pilot.twice_power(pilot.binary_exponent(native) - (precision - 1)))
                screen = pilot.PROVISIONAL_SCREEN[family][index]
                record_stat(overall, (compiler, optimization, family, index), ulp,
                            relative, tag, hexx, screen)
                record_stat(layers, (family, layer, index), ulp,
                            relative, tag, hexx, screen)
    print(f"PASS: {compiler} -{optimization}: {len(cases)} native requests; "
          "C23 V3 self-test, ABI profile, four-output exact-input comparison")


def run() -> None:
    """Execute every qualified research build and print inspectable evidence."""
    verify_research_inputs()
    model, pilot = get_pilot()
    cases = make_cases(model, pilot)
    counts = defaultdict(int)
    for family, tag, _, _ in cases:
        counts[family, tag] += 1
    checksum = catalog_sha256(cases)
    print("===== A1-N4 SECOND-SEED INVENTORY =====")
    print(f"catalog_sha256={checksum}")
    print(f"case_count={len(cases)}; per_family="
          f"{len(cases) // len(pilot.FAMILIES)}; "
          f"random_per_family={8 * FRESH_PER_BAND}; near_per_family={6 * NEAR_PER_TRANSITION}")
    print("case_types=" + "; ".join(f"{f}:{k}:{n}" for (f, k), n in sorted(counts.items())))
    print("Fresh second-seed points exclude ALL pilot inputs and historical stress inputs;")
    print("named regression sweeps may overlap earlier work intentionally.")
    print("===== TOOLCHAIN PROFILE =====")
    print(f"platform={platform.system()} {platform.machine()}, python={platform.python_version()}, "
          f"libc={platform.libc_ver()!r}")
    for cc in COMPILERS:
        print(f"{cc}=" + command([cc, "--version"]).splitlines()[0])
    print("native_compilation_flags=-std=c23 -O0/-O2 -Wall -Wextra -Wpedantic "
          "-Werror -fno-fast-math -ffp-contract=off")

    with localcontext() as ctx:
        ctx.prec = 110
        answers = {(family, hexx): model.reference(z) for family, _tag, hexx, z in cases}
    if len(answers) != len(cases):
        raise AssertionError("Duplicate oracle key")
    print("PASS: independent 110-digit D01-D09 oracle constructed for every exact-native input")

    overall: dict = {}
    layers: dict = {}
    with tempfile.TemporaryDirectory(prefix="bbtc_a1_n4_dense_") as temporary:
        for cc in COMPILERS:
            for opt in OPTIMIZATIONS:
                run_one(pilot, cases, answers, cc, opt, Path(temporary), overall, layers)

    print("===== OVERALL EMPIRICAL ERRORS =====")
    print("OVERALL,compiler,opt,family,quantity,count,max_ulp,p95_ulp,p99_ulp,"
          "max_relative,screen_exceed,worst_category,worst_native_input")
    for (cc, opt, family, index), data in sorted(overall.items()):
        vals = data["ulp"]
        print(f"OVERALL,{cc},{opt},{family},{QUANTITIES[index]},"
              f"{len(vals)},{data['max_ulp']:.6f},"
              f"{percentile_nearest_rank(vals, 95):.6f},"
              f"{percentile_nearest_rank(vals, 99):.6f},"
              f"{data['max_rel']:.5E},{data['screen']},"
              f"{data['worst'][0]},{data['worst'][1]}")

    print("===== PER-LAYER EMPIRICAL ERRORS (ALL FOUR BUILDS) =====")
    print("LAYER,family,layer_index,quantity,count,max_ulp,p99_ulp,"
          "max_relative,screen_exceed,worst_category,worst_native_input")
    for (family, layer, index), data in sorted(layers.items()):
        vals = data["ulp"]
        print(f"LAYER,{family},{layer},{QUANTITIES[index]},"
              f"{len(vals)},{data['max_ulp']:.6f},"
              f"{percentile_nearest_rank(vals, 99):.6f},"
              f"{data['max_rel']:.5E},{data['screen']},"
              f"{data['worst'][0]},{data['worst'][1]}")

    total_over = sum(d["screen"] for d in overall.values())
    if total_over:
        print(f"WARNING: {total_over} provisional screening flags; review individual inputs")
    else:
        print("OBSERVATION: no provisional screening exceedance in these sampled outputs")
    print("===== A1-N4 SECOND-SEED DENSE QUALIFICATION PASS =====")
    print("NOTE: finite samples, unapproved ULP limits, no certified global error bound;")
    print("      untouched V3 research code, not production integration or API certification.")


if __name__ == "__main__":
    run()
