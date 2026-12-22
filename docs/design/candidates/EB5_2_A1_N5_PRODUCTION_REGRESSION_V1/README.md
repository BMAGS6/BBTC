# BBTC A1-N5: direct production evaluator regression V1

This is a qualification aid for the opt-in direct USSA76 A1 candidate. It is
not a released contract, a global numerical error bound, or a new atmospheric
model. It tests the new `src/external/ussa76_a1_{float,double,long_double}.c`
translation units, **not** the historical V3 evaluator.

The runner verifies the frozen A1-N4 source fingerprints before importing the
independent, 110-digit `Decimal` scientific oracle and second-seed catalog.
The catalog contains 5,994 exact native inputs: 5,040 fresh seeded cases and
954 named regression cases. All four output quantities are checked for each
input under GCC/Clang at `-O0` and `-O2`. Native input hexadecimal text is
echoed back by the C driver and checked against the original exact rational
before any numerical output is scored. The accepted N5-07 empirical ceilings
are 4/16/16/4 ULP (`float`), 4/16/8/4 (`double`), and 4/16/16/4
(`long double`) in kinetic temperature, pressure, density, formal sound order.
An exceedance fails; it must be investigated, never silently re-budgeted.

From this directory on a supported Linux x86-64 host with Python 3.11+, GCC,
Clang and the opt-in A1 sources present:

```sh
sha256sum --check SHA256SUMS
PYTHONDONTWRITEBYTECODE=1 python3 run_production_regression.py
```

The runner prints source SHA-256 identities, compiler versions and flags, then
per-family/output maxima, relative errors, witnesses and gate status. Capture
its full output outside the repository and hash the resulting log. Build
executables exist only in a temporary directory. No historical research file,
manifest, reference answer, or sealed EB5.1 source is changed. The direct C
compilation checks the same new production translation units and strict flags;
it complements the separate CMake/CTest integration and sanitizer runs.

The profile is conditional on its actual compiler, libc/libm, flags, native
radix-two 24/53/64-bit floating formats, and 4/8/16-byte storage. Passing the
finite catalog does not establish universal platform support or a proved
worst-case ULP bound. Read-only concurrent sampling and public status
precedence are separate production acceptance checks.
