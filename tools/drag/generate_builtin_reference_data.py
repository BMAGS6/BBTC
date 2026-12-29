#!/usr/bin/env python3
"""Generate the built-in reference drag data translation unit.

This is a one-way data transformation: read the nine authenticated
Cd/Mach CSV files (G1, G2, G5, G6, G7, G8, GI, GS, RA4), structurally
validate them, and emit ``src/external/reference_drag_builtin_data.c``.

The generated file contains static coefficient arrays for float, double,
and long double precision, plus the descriptor arrays that the public
built-in API uses. GL is intentionally absent: its descriptor slot is
``{NULL, 0}`` at every precision.

This tool DOES NOT:
  - download anything from the network
  - silently repair, reorder, or resample the source data
  - infer physical meaning or scientific qualification
  - modify the catalog's built_in_available or qualification flags

It DOES:
  - preserve the exact decimal text of each source CSV value
  - emit one precision-specific array per model, with the appropriate
    C literal suffix (f, none, L) so the compiler parses each source
    decimal independently into that precision's nearest representation
  - validate structural invariants (finite, nonnegative Mach,
    positive Cd, strict Mach monotonicity) before emitting

Precision handling, in particular:

The source CSV values are decimal text (e.g. "0.2629"). If the generator
emitted double literals and derived float/long double from those, then
the long double table would receive ``(long double)closest_double_to_0.2629``
rather than ``closest_long_double_to_0.2629``. These differ: the long
double representation is closer to the intended decimal value.

Instead, the generator emits the source text with the precision-appropriate
suffix: "0.2629f", "0.2629", "0.2629L". Each is a valid C literal whose
compiler-side conversion gives the nearest representable value in that
precision. No precision is derived by rounding another. In particular,
long double is NOT silently widened from double: it gets its own best
representation of the source decimal.

Usage::

    python3 tools/drag/generate_builtin_reference_data.py \\
        --input-dir "$HOME/BBTC_Research/Drag_1b/csv" \\
        --output src/external/reference_drag_builtin_data.c

Exit status::

    0  Data generated successfully.
    1  Input or structural validation failed; no output was written.
"""

from __future__ import annotations

import argparse
from decimal import Decimal, InvalidOperation
from pathlib import Path
import sys

# Models with Cd/Mach data. GL is intentionally excluded.
CD_MODELS = ["G1", "G2", "G5", "G6", "G7", "G8", "GI", "GS", "RA4"]

# Catalog enum order, matching reference_drag_catalog.h.
# Used only for deterministic emission of the descriptor arrays; the
# actual index binding is via C designated initializers.
ENUM_ORDER = ["G1", "G2", "G5", "G6", "G7", "G8", "GI", "GL", "GS", "RA4"]


class GenerationError(ValueError):
    """The source data cannot be safely turned into built-in arrays."""


def parse_csv(path: Path, model: str) -> list[tuple[str, str]]:
    """Parse one Mach,Cd CSV file into [(mach_text, cd_text), ...].

    Preserves the exact decimal text of each field. Structural validation
    is performed against the Decimal values, but the original text is
    what gets emitted so that each precision can parse it independently.
    """
    try:
        raw = path.read_text(encoding="utf-8-sig")
    except OSError as exc:
        raise GenerationError(f"{model}: cannot read {path}: {exc}") from exc
    except UnicodeDecodeError as exc:
        raise GenerationError(f"{model}: not UTF-8 text: {exc}") from exc

    pairs: list[tuple[str, str]] = []
    for lineno, line in enumerate(raw.splitlines(), 1):
        stripped = line.strip()
        if not stripped:
            continue
        fields = [f.strip() for f in stripped.split(",")]
        if len(fields) != 2:
            raise GenerationError(
                f"{model}:{lineno}: expected 2 comma-separated fields, "
                f"got {len(fields)}: {line!r}"
            )
        mach_text, cd_text = fields
        try:
            mach = Decimal(mach_text)
            cd = Decimal(cd_text)
        except InvalidOperation as exc:
            raise GenerationError(
                f"{model}:{lineno}: invalid decimal: {line!r}"
            ) from exc
        if not mach.is_finite() or not cd.is_finite():
            raise GenerationError(f"{model}:{lineno}: nonfinite value")
        if mach < 0:
            raise GenerationError(f"{model}:{lineno}: negative Mach {mach}")
        if cd <= 0:
            raise GenerationError(f"{model}:{lineno}: nonpositive Cd {cd}")
        if pairs:
            prev_mach = Decimal(pairs[-1][0])
            if mach <= prev_mach:
                raise GenerationError(
                    f"{model}:{lineno}: Mach not strictly increasing "
                    f"({mach} <= {prev_mach})"
                )
        pairs.append((mach_text, cd_text))

    if len(pairs) < 2:
        raise GenerationError(f"{model}: fewer than 2 records")
    return pairs


def emit_preamble(f) -> None:
    f.write('''/*
 * ============================================================================
 * GENERATED FILE — DO NOT HAND-EDIT
 * ============================================================================
 *
 * Built-in reference drag Cd(Mach) coefficient arrays, Drag-1b3c.
 *
 * Generated by tools/drag/generate_builtin_reference_data.py from the
 * authenticated JBM Ballistics source CSVs (G1, G2, G5, G6, G7, G8, GI,
 * GS, RA4). To change the data, regenerate from source. Do not edit here.
 *
 * Source provenance:
 *   - JBM Ballistics, https://jbmballistics.com/downloads.html
 *   - Original numerical identities documented in Drag-1b0
 *   - Source hash manifest in the author's BBTC research directory
 *
 * Licensing assumption: the project has decided to proceed with these
 * historical numerical drag data under a working public-domain /
 * unrestricted-use assumption based on U.S. government historical
 * provenance and JBM's public-use statement. This is a project
 * engineering decision, not a completed legal determination. See
 * docs/design/DRAG_1B3C_BUILTIN_REFERENCE_DATA.md.
 *
 * Precision handling: each precision (float, double, long double) is
 * emitted from the exact source decimal text with the appropriate C
 * literal suffix. The compiler parses each source decimal independently
 * into that precision's nearest representation. No precision is derived
 * from another by rounding. In particular, long double is NOT silently
 * widened from double; it receives its own best representation of the
 * source decimal.
 *
 * GL is intentionally absent. Its descriptor slot is {NULL, 0} at every
 * precision. GL is a historical velocity-indexed G-function, not a
 * Cd(Mach) table, and must not be treated as one. See Drag-1a, Drag-1b0,
 * and reference_drag_catalog.c.
 * ============================================================================
 */
#include "reference_drag_builtin_internal.h"

#include <stddef.h>

''')


def emit_model_arrays(f, model: str, pairs: list[tuple[str, str]]) -> None:
    lower = model.lower()
    for suffix, c_suffix in (
        ("float", "f"),
        ("double", ""),
        ("long_double", "L"),
    ):
        f.write(f'/** @brief {model} Cd(Mach) — {suffix} precision. */\n')
        f.write(f'static const bbtc_eb_reference_drag_node_{suffix}_t\n')
        f.write(f'bbtc_reference_drag_builtin_{lower}_{suffix}[] =\n')
        f.write('{\n')
        for mach_text, cd_text in pairs:
            f.write(
                f'    {{{mach_text}{c_suffix}, '
                f'{cd_text}{c_suffix}}},\n'
            )
        f.write('};\n\n')


def emit_descriptors(f, model_counts: dict[str, int]) -> None:
    """Emit the three precision-specific descriptor arrays.

    GL is emitted as {NULL, 0} at every precision. Designated initializers
    bind each entry to its catalog enum value so the descriptor array's
    index mapping is explicit in the source rather than positional.
    """
    for suffix in ("float", "double", "long_double"):
        f.write(
            f'/** @brief Descriptor array indexed by catalog enum value '
            f'({suffix}). */\n'
        )
        f.write(
            f'const bbtc_reference_drag_builtin_descriptor_{suffix}_t\n'
        )
        f.write(
            f'bbtc_reference_drag_builtin_descriptors_{suffix}'
            f'[BBTC_REFERENCE_DRAG_BUILTIN_MODEL_COUNT] =\n'
        )
        f.write('{\n')
        for model in ENUM_ORDER:
            if model in model_counts:
                count = model_counts[model]
                lower = model.lower()
                f.write(
                    f'    [BBTC_EB_REFERENCE_DRAG_{model}] = '
                    f'{{bbtc_reference_drag_builtin_{lower}_{suffix}, '
                    f'{count}}},\n'
                )
            else:
                f.write(
                    f'    [BBTC_EB_REFERENCE_DRAG_{model}] = {{NULL, 0}},\n'
                )
        f.write('};\n\n')


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--input-dir",
        type=Path,
        required=True,
        help="Directory containing G1.csv, G2.csv, ..., RA4.csv",
    )
    ap.add_argument(
        "--output",
        type=Path,
        required=True,
        help=(
            "Output .c file (usually "
            "src/external/reference_drag_builtin_data.c)"
        ),
    )
    args = ap.parse_args()

    model_pairs: dict[str, list[tuple[str, str]]] = {}
    model_counts: dict[str, int] = {}
    for model in CD_MODELS:
        path = args.input_dir / f"{model}.csv"
        if not path.exists():
            print(
                f"error: {model}: missing source CSV {path}",
                file=sys.stderr,
            )
            return 1
        try:
            pairs = parse_csv(path, model)
        except GenerationError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 1
        model_pairs[model] = pairs
        model_counts[model] = len(pairs)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8") as f:
        emit_preamble(f)
        for model in CD_MODELS:
            emit_model_arrays(f, model, model_pairs[model])
        emit_descriptors(f, model_counts)

    total = sum(model_counts.values())
    print(
        f"wrote {args.output} ({total} records across "
        f"{len(CD_MODELS)} models)",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
