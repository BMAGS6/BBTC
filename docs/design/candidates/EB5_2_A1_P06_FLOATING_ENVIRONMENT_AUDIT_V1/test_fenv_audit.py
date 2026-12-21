#!/usr/bin/env python3
"""Structural self-tests for the bounded P06 C23 floating-environment audit."""
from __future__ import annotations

from pathlib import Path
import hashlib
import run_fenv_audit as audit

HERE = Path(__file__).resolve().parent


def main() -> None:
    audit.verify_sources()
    conv = audit.load_convergence()
    published = conv.load_published_oracle()
    cases = conv.target_cases(published)
    assert len(cases) == 89
    assert set(f for f, _z, _label in cases) == set(audit.FAMILIES)
    assert all(conv.fraction_from_hex(hex_from_native(z)) == z for _f, z, _ in cases)
    print("PASS: immutable V3 and convergence identities; 89 exact native cases")

    for cc in audit.COMPILERS:
        for opt in audit.OPTIMIZATIONS:
            base = audit.flags(cc, opt, strict=False)
            strict = audit.flags(cc, opt, strict=True)
            assert all(flag in base for flag in ("-std=c23", "-fno-fast-math", "-ffp-contract=off"))
            assert strict[:len(base)] == base
            if cc == "gcc":
                assert "-frounding-math" in strict
                assert "-fexcess-precision=standard" in strict
                assert "-ffp-model=strict" not in strict
            else:
                assert "-ffp-model=strict" in strict
                assert "-frounding-math" not in strict
    probe = (HERE / "fenv_probe.c").read_text(encoding="utf-8")
    assert "#pragma STDC FENV_ACCESS ON" in probe
    assert "volatile long double l_result" in probe
    assert "fegetround()" in probe and "fesetround(" in probe
    assert "FE_UPWARD" in probe and "FE_DOWNWARD" in probe and "FE_TOWARDZERO" in probe
    print("PASS: GCC/Clang explicit profile selection and native midpoint probe shape")

    for line in (HERE / "SHA256SUMS").read_text(encoding="utf-8").splitlines():
        expected, name = line.split(maxsplit=1)
        assert hashlib.sha256((HERE / name).read_bytes()).hexdigest() == expected
    print("PASS: local manifest integrity")
    print("===== A1 P06 FENV AUDIT STRUCTURAL TESTS PASS =====")


def hex_from_native(z):
    if z == 0:
        return "0x0p+0"
    n = z.numerator
    e = -(z.denominator.bit_length() - 1)
    while n % 2 == 0:
        n //= 2
        e += 1
    return f"0x{n:x}p{e:+d}"


if __name__ == "__main__":
    main()
