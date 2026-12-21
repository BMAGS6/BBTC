#!/usr/bin/env python3
"""Structural invariants for read-only V3 stage-attribution research."""
from __future__ import annotations

from fractions import Fraction
import run_targeted_attribution as run


def main() -> None:
    run.verify_sources()
    conv = run.load_convergence()
    oracle = conv.load_published_oracle()
    cases = conv.target_cases(oracle)
    assert len(cases) == 89
    assert len({(f, z) for f, z, _ in cases}) == 89
    assert len([1 for _, _, labels in cases for label in labels.split(";")
                if label.startswith("witness:")]) == 12
    assert {f for f, _, _ in cases} == set(run.FAMILIES)
    for family, z, _labels in cases:
        assert run.parse_hex(run.exact_hex(z), conv) == z
        expected_layer, intermediate = run.reference_stages(z, conv)
        assert expected_layer == conv.exact_layer(z)
        assert set(intermediate) == set(run.STAGES)
        assert all(v > 0 for key, v in intermediate.items() if key != "dh_m")
    for family in run.FAMILIES:
        original = (run.V3 / "threshold_fma" / f"evaluator_{family}.c").read_text()
        copy = run.instrument(original, family)
        assert copy.count("TRACE\\t") == 1
        assert copy.count("    *out_sample = result;") == 1
        assert copy.count("    return A13_STATUS_SUCCESS;") == 1
        assert copy.count("#include <stdio.h>") == 1
        assert original.count("#include <stdio.h>") == 0
        for name in run.STAGES:
            assert name in copy
        if family == "long_double":
            assert "%La" in copy
        if family == "float":
            assert "(double)geometric_altitude_m" in copy
        try:
            run.instrument(copy, family)
        except RuntimeError:
            pass
        else:
            raise AssertionError("Reinstrumentation must be rejected")
    mock_z = Fraction(10)
    one = ("TRACE\tfloat\t0xap+0\t0\t" +
           "\t".join("0x1p+0" for _ in run.STAGES))
    trace = run.parse_trace(one, [("float", mock_z, "mock")], conv)
    assert trace[0][0] == 0
    assert all(value == 1 for value in trace[0][1].values())
    print("PASS: pinned research sources, 89 native cases, published reference consistency")
    print("PASS: temp-only V3 instrumentation and exact trace parsing invariants")
    print("===== A1-N4 V3 TARGETED ATTRIBUTION STRUCTURAL TESTS PASS =====")


if __name__ == "__main__":
    main()
