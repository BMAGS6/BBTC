#!/usr/bin/env python3
"""Run experimental C23 exact-threshold reference under GCC/Clang sanitizers."""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent
SRC = ROOT / "portable_boundaries.c"


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="bbtc_n3_sanitizers_") as temp:
        for compiler in ("gcc", "clang"):
            for kind in ("address", "undefined"):
                output = Path(temp) / f"{compiler}_{kind}"
                command = [compiler, "-std=c2x", "-O1", "-g", "-Wall", "-Wextra",
                           "-Werror", "-pedantic", "-fno-omit-frame-pointer",
                           f"-fsanitize={kind}", str(SRC), "-lm", "-o", str(output)]
                subprocess.run(command, check=True, stdout=subprocess.PIPE,
                               stderr=subprocess.PIPE, text=True)
                environment = dict(os.environ)
                environment["ASAN_OPTIONS"] = "detect_leaks=0:halt_on_error=1"
                environment["UBSAN_OPTIONS"] = "halt_on_error=1:print_stacktrace=1"
                result = subprocess.run([str(output)], check=True, env=environment,
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
                if result.stderr or len(result.stdout.splitlines()) != 3 + 18 + 90 + 3:
                    raise AssertionError(f"Unexpected sanitizer output: {compiler} {kind}: {result.stderr}")
                print(f"PASS: {compiler} {kind}: 18 transitions, 90 neighbors, "
                      "3 native FMA witnesses, no sanitizer diagnostics")
    print("PASS: all four A1-N3 portability reference sanitizer configurations")


if __name__ == "__main__":
    main()
