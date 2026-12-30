#!/usr/bin/env python3
"""Independent numerical validation for the BBTC trajectory facade.

This tool is a deliberately separate reimplementation of the physics the
current ``bbtc trajectory`` facade uses:

  - constant atmosphere (density and sound speed fixed from the case);
  - axial drag from a G-function table, scaled by the form factor
    ``i = SD / BC``;
  - drag applied along the *fixed body +X axis* (the engine carries no
    aerodynamic moments, so the body does not weathercock);
  - gravity along world -Z;
  - classical fourth-order Runge-Kutta with a fixed step.

It compares the independent solver against the engine's CSV output and,
optionally, against a published manufacturer trajectory table.  The
engine comparison is the numerical validation: both implementations
integrate the same equations, so agreement should be at roundoff level.
The published comparison is a model-fidelity check: the current
zero-yaw/fixed-attitude model is not expected to match a real trajectory
at long range, and the differences are reported rather than hidden.

Usage::

    python3 tools/validation/validate_trajectory.py \\
        --bbtc build-gcc-Debug/apps/bbtc/bbtc \\
        --drag-table drag_function_tables/G7.csv \\
        --report validation_1_report.json

    python3 tools/validation/validate_trajectory.py --self-test

Exit status::

    0  Validation passed (engine/reference within tolerance and self-test OK).
    1  Validation failed, or the reference solver self-test failed.
    2  Tool-level error (missing file, engine failure, malformed input).
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import re
import subprocess
import sys
from pathlib import Path

GRAIN_TO_KG = 6.479891e-5
INCH_TO_M = 0.0254
LB_IN2_TO_KG_M2 = 703.069579639

# Published Hornady .308 Win 168 gr ELD Match dope card, 100 yd zero,
# sight height 1.5 in, MV 2700 fps, G7 BC 0.263 (banded).  Source:
# taluscamo.com zero-target-builder dope card, data checked 2026-10-10.
# Columns: range (yd), drop relative to line of sight (in), velocity (fps).
HORNADY_168_ELD_PUBLISHED = (
    (100,   0.0, 2527),
    (150,  -1.2, 2443),
    (200,  -4.0, 2360),
    (250,  -8.2, 2278),
    (300, -14.2, 2197),
    (350, -21.9, 2118),
    (400, -31.6, 2040),
    (450, -43.3, 1962),
    (500, -57.4, 1886),
)


def load_drag_table(path: Path) -> list[tuple[float, float]]:
    """Read a two-column Mach,Cd CSV; skip blank lines and a header."""
    nodes: list[tuple[float, float]] = []
    for raw in path.read_text(encoding="utf-8-sig").splitlines():
        line = raw.strip()
        if not line:
            continue
        parts = re.split(r"[,\s]+", line)
        if len(parts) != 2:
            continue
        try:
            mach = float(parts[0])
            cd = float(parts[1])
        except ValueError:
            continue
        nodes.append((mach, cd))
    if len(nodes) < 2:
        raise ValueError(f"{path}: fewer than two valid Mach,Cd rows")
    return nodes


def interp_cd(nodes: list[tuple[float, float]], mach: float) -> float:
    """Piecewise-linear Cd(Mach), matching the engine's linear table."""
    if mach <= nodes[0][0]:
        return nodes[0][1]
    if mach >= nodes[-1][0]:
        return nodes[-1][1]
    lo, hi = 0, len(nodes) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if nodes[mid][0] <= mach:
            lo = mid
        else:
            hi = mid
    x0, y0 = nodes[lo]
    x1, y1 = nodes[hi]
    return y0 + (mach - x0) / (x1 - x0) * (y1 - y0)


@dataclasses.dataclass
class Case:
    model: str
    nodes: list[tuple[float, float]]
    bc: float
    mass_gr: float
    diameter_in: float
    mv_fps: float
    sight_height_in: float
    zero_range_yd: float
    rho: float = 1.225
    a: float = 340.0
    g: float = 9.80665
    azimuth: float = 0.0

    mass_kg: float = dataclasses.field(init=False)
    diameter_m: float = dataclasses.field(init=False)
    mv_mps: float = dataclasses.field(init=False)
    sight_height_m: float = dataclasses.field(init=False)
    zero_range_m: float = dataclasses.field(init=False)
    area_m2: float = dataclasses.field(init=False)
    form_factor: float = dataclasses.field(init=False)

    def __post_init__(self) -> None:
        self.mass_kg = self.mass_gr * GRAIN_TO_KG
        self.diameter_m = self.diameter_in * INCH_TO_M
        self.mv_mps = self.mv_fps * 0.3048
        self.sight_height_m = self.sight_height_in * 0.0254
        self.zero_range_m = self.zero_range_yd * 0.9144
        self.area_m2 = math.pi * (self.diameter_m * 0.5) ** 2
        sd = self.mass_kg / (self.diameter_m * self.diameter_m)
        bc_si = self.bc * LB_IN2_TO_KG_M2
        self.form_factor = sd / bc_si


def make_context(case: Case, elevation_rad: float) -> dict:
    ce = math.cos(elevation_rad)
    se = math.sin(elevation_rad)
    ca = math.cos(case.azimuth)
    sa = math.sin(case.azimuth)
    return {
        "nodes": case.nodes,
        "i": case.form_factor,
        "m": case.mass_kg,
        "S": case.area_m2,
        "rho": case.rho,
        "a": case.a,
        "g": case.g,
        "mv": case.mv_mps,
        "ux": ce * ca,
        "uy": ce * sa,
        "uz": se,
    }


def deriv(state: tuple[float, ...], ctx: dict) -> tuple[float, ...]:
    x, y, z, vx, vy, vz = state
    speed = math.sqrt(vx * vx + vy * vy + vz * vz)
    mach = speed / ctx["a"]
    cd = ctx["i"] * interp_cd(ctx["nodes"], mach)
    q = 0.5 * ctx["rho"] * speed * speed
    a_drag = -(q * ctx["S"] * cd / ctx["m"])
    return (
        vx, vy, vz,
        a_drag * ctx["ux"],
        a_drag * ctx["uy"],
        a_drag * ctx["uz"] - ctx["g"],
    )


def rk4_step(state: tuple[float, ...], h: float, ctx: dict) -> tuple[float, ...]:
    k1 = deriv(state, ctx)
    s2 = tuple(s + 0.5 * h * k for s, k in zip(state, k1))
    k2 = deriv(s2, ctx)
    s3 = tuple(s + 0.5 * h * k for s, k in zip(state, k2))
    k3 = deriv(s3, ctx)
    s4 = tuple(s + h * k for s, k in zip(state, k3))
    k4 = deriv(s4, ctx)
    return tuple(
        s + h * (a + 2 * b + 2 * c + d) / 6
        for s, a, b, c, d in zip(state, k1, k2, k3, k4)
    )


def run_reference(
    ctx: dict,
    dt: float,
    max_time: float,
    max_distance: float = 1.0e9,
    ground_z: float = -1.0e9,
) -> list[dict]:
    """Integrate the reference trajectory; sample cadence equals the step."""
    state = (
        0.0, 0.0, 0.0,
        ctx["mv"] * ctx["ux"],
        ctx["mv"] * ctx["uy"],
        ctx["mv"] * ctx["uz"],
    )
    samples: list[dict] = []
    t = 0.0

    def record() -> None:
        x, y, z, vx, vy, vz = state
        speed = math.sqrt(vx * vx + vy * vy + vz * vz)
        mach = speed / ctx["a"]
        cd = ctx["i"] * interp_cd(ctx["nodes"], mach)
        q = 0.5 * ctx["rho"] * speed * speed
        samples.append({
            "t": t, "x": x, "y": y, "z": z,
            "vx": vx, "vy": vy, "vz": vz,
            "mach": mach, "cd": cd, "q": q,
        })

    record()
    while True:
        state = rk4_step(state, dt, ctx)
        t += dt
        record()
        if state[2] < ground_z:
            break
        if t >= max_time:
            break
        if math.hypot(state[0], state[1]) >= max_distance:
            break
    return samples


def run_engine(
    bbtc: Path,
    case: Case,
    elevation_rad: float,
    dt: float,
    max_time: float,
    ground_z: float = -1000.0,
) -> list[dict]:
    cmd = [
        str(bbtc), "trajectory",
        "--model", case.model,
        "--bc", repr(case.bc),
        "--bc-unit", "lb-in2",
        "--mass-gr", repr(case.mass_gr),
        "--diameter-in", repr(case.diameter_in),
        "--mv", repr(case.mv_mps),
        "--elevation-deg", repr(math.degrees(elevation_rad)),
        "--azimuth-deg", "0",
        "--origin-z", "0",
        "--ground-z", repr(ground_z),
        "--max-time", repr(max_time),
        "--sample-interval", repr(dt),
        "--format", "csv",
        "--quiet",
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(
            f"engine failed ({proc.returncode}): {proc.stderr.strip()}"
        )
    rows = list(csv_reader(proc.stdout))
    if not rows:
        raise RuntimeError("engine produced no CSV rows")
    header = rows[0]
    samples = []
    for row in rows[1:]:
        d = dict(zip(header, row))
        samples.append({
            "t": float(d["time_s"]),
            "x": float(d["position_x_m"]),
            "y": float(d["position_y_m"]),
            "z": float(d["position_z_m"]),
            "vx": float(d["velocity_x_m_per_s"]),
            "vy": float(d["velocity_y_m_per_s"]),
            "vz": float(d["velocity_z_m_per_s"]),
            "mach": float(d["mach_number"]),
            "cd": float(d["drag_coefficient"]),
            "q": float(d["dynamic_pressure_pa"]),
        })
    return samples


def csv_reader(text: str):
    import csv
    return list(csv.reader(text.splitlines()))


def rel(a: float, b: float) -> float:
    return abs(a - b) / max(abs(a), abs(b), 1.0e-30)


def compare(ref: list[dict], eng: list[dict]) -> dict:
    n = min(len(ref), len(eng))
    keys = ("x", "y", "z", "vx", "vy", "vz", "mach", "cd", "q")
    max_rel = {k: 0.0 for k in keys}
    for i in range(n):
        for k in keys:
            e = rel(ref[i][k], eng[i][k])
            if e > max_rel[k]:
                max_rel[k] = e
    return {
        "samples_reference": len(ref),
        "samples_engine": len(eng),
        "compared_samples": n,
        "max_relative_error": max_rel,
    }


def sample_z_at_x(traj: list[dict], x_target: float) -> float | None:
    for i in range(1, len(traj)):
        if traj[i]["x"] >= x_target:
            x0, z0 = traj[i - 1]["x"], traj[i - 1]["z"]
            x1, z1 = traj[i]["x"], traj[i]["z"]
            f = (x_target - x0) / (x1 - x0)
            return z0 + f * (z1 - z0)
    return None


def sample_speed_at_x(traj: list[dict], x_target: float) -> float | None:
    for i in range(1, len(traj)):
        if traj[i]["x"] >= x_target:
            x0, s0 = traj[i - 1]["x"], math.sqrt(
                traj[i - 1]["vx"] ** 2
                + traj[i - 1]["vy"] ** 2
                + traj[i - 1]["vz"] ** 2
            )
            x1, s1 = traj[i]["x"], math.sqrt(
                traj[i]["vx"] ** 2
                + traj[i]["vy"] ** 2
                + traj[i]["vz"] ** 2
            )
            f = (x_target - x0) / (x1 - x0)
            return s0 + f * (s1 - s0)
    return None


def solve_elevation(case: Case, dt: float = 0.001) -> float:
    lo, hi = 0.0, math.radians(5.0)
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        traj = run_reference(
            make_context(case, mid), dt, 5.0, 1.0e9, -1.0e9
        )
        z = sample_z_at_x(traj, case.zero_range_m)
        if z is None:
            raise RuntimeError("trajectory did not reach the zero range")
        if z - case.sight_height_m < 0.0:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def external_comparison(case: Case, elevation_rad: float) -> list[dict]:
    traj = run_reference(
        make_context(case, elevation_rad), 0.005, 5.0, 1.0e9, -1.0e9
    )
    out = []
    for yd, drop_in, fps in HORNADY_168_ELD_PUBLISHED:
        x = yd * 0.9144
        z = sample_z_at_x(traj, x)
        speed = sample_speed_at_x(traj, x)
        if z is None or speed is None:
            continue
        ref_drop_in = (z - case.sight_height_m) / 0.0254
        ref_fps = speed / 0.3048
        out.append({
            "range_yd": yd,
            "published_drop_in": drop_in,
            "reference_drop_in": ref_drop_in,
            "drop_difference_in": ref_drop_in - drop_in,
            "published_fps": fps,
            "reference_fps": ref_fps,
            "fps_difference": ref_fps - fps,
        })
    return out


def self_test() -> int:
    nodes = [(0.0, 0.0), (1.0, 1.0), (2.0, 0.0)]
    assert abs(interp_cd(nodes, 0.5) - 0.5) < 1.0e-15
    assert abs(interp_cd(nodes, 1.5) - 0.5) < 1.0e-15
    assert interp_cd(nodes, 1.0) == 1.0

    # Free-flight parabola: rho = 0 removes drag, so z(t) is analytic.
    case = Case(
        model="G7", nodes=nodes, bc=1.0, mass_gr=168.0,
        diameter_in=0.308, mv_fps=2700.0, sight_height_in=1.5,
        zero_range_yd=100.0, rho=0.0,
    )
    elevation = math.radians(30.0)
    ctx = make_context(case, elevation)
    traj = run_reference(ctx, 0.001, 1.0, 1.0e9, -1.0e9)
    t_end = traj[-1]["t"]
    vz0 = case.mv_mps * math.sin(elevation)
    z_expected = vz0 * t_end - 0.5 * case.g * t_end * t_end
    z_error = abs(traj[-1]["z"] - z_expected)
    if z_error > 1.0e-9:
        print(f"self-test: free-flight z error {z_error:.3e}", file=sys.stderr)
        return 1

    print("self-test: interpolation and free-flight analytic checks passed")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--bbtc", type=Path)
    ap.add_argument("--drag-table", type=Path,
                    default=Path("drag_function_tables/G7.csv"))
    ap.add_argument("--report", type=Path)
    args = ap.parse_args()

    if args.self_test:
        return self_test()

    if args.bbtc is None:
        print("--bbtc is required unless --self-test is given", file=sys.stderr)
        return 2

    nodes = load_drag_table(args.drag_table)
    case = Case(
        model="G7", nodes=nodes,
        bc=0.263, mass_gr=168.0, diameter_in=0.308, mv_fps=2700.0,
        sight_height_in=1.5, zero_range_yd=100.0,
    )
    elevation = solve_elevation(case)
    dt = 0.005
    max_time = 5.0

    ref = run_reference(make_context(case, elevation), dt, max_time)
    eng = run_engine(args.bbtc, case, elevation, dt, max_time)
    cmp = compare(ref, eng)

    tolerance = 1.0e-8
    within = all(v <= tolerance for v in cmp["max_relative_error"].values())

    ext = external_comparison(case, elevation)
    report = {
        "case": {
            "model": case.model,
            "bc_lb_in2": case.bc,
            "mass_gr": case.mass_gr,
            "diameter_in": case.diameter_in,
            "mv_fps": case.mv_fps,
            "sight_height_in": case.sight_height_in,
            "zero_range_yd": case.zero_range_yd,
            "form_factor": case.form_factor,
            "elevation_deg": math.degrees(elevation),
        },
        "engine_vs_reference": cmp,
        "tolerance": tolerance,
        "within_tolerance": within,
        "external_comparison": ext,
    }
    if args.report:
        args.report.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print(json.dumps(report, indent=2))
    return 0 if within else 1


if __name__ == "__main__":
    raise SystemExit(main())
