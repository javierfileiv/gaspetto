#!/usr/bin/env python3
"""Analyse one slot report printed by the bench's T command.

Reads the text of one slot, from the `--- TUNE, slot N ---` line through the
`redo a type` line. With the current bench firmware, copy the block between
`--- BEGIN TUNE REPORT ---` and `--- END TUNE REPORT ---`.

Examples:
    python3 tools/tune_report.py tune-slot-12.txt
    python3 tools/tune_report.py --clipboard
    pbpaste | python3 tools/tune_report.py
    xclip -o | python3 tools/tune_report.py

The script is read-only: it never edits the threshold header.
"""

from __future__ import annotations

import argparse
import re
import statistics
import subprocess
import sys
from pathlib import Path

BAND_ORDER = ["FORWARD", "TURN_RIGHT", "EMPTY", "LOOP_CALL", "TURN_LEFT"]
TYPE_BY_BAND = {
    "FORWARD": "green 4mm",
    "TURN_RIGHT": "yellow 1mm",
    "LOOP_CALL": "red 1mm",
    "TURN_LEFT": "blue 4mm",
}
KEY_BY_TYPE = {
    "green 4mm": "1",
    "yellow 1mm": "2",
    "red 1mm": "3",
    "blue 4mm": "4",
}
DEFAULT_HEADER = (
    Path(__file__).resolve().parent.parent
    / "soft/emu-pc/targets/gbox/include/piece_thresholds.h"
)
ROUND_STEP = 5


def round5(value: int) -> int:
    if value <= 0:
        return 0
    if value >= 65530:
        return 65530
    return ((value + (ROUND_STEP // 2)) // ROUND_STEP) * ROUND_STEP


def parse_report(text: str) -> dict:
    slot = None
    empty = None
    bands = {}
    row = None
    exact_rows = {}
    pieces = {hint: [] for hint in TYPE_BY_BAND.values()}

    for line in text.splitlines():
        match = re.search(r"--- TUNE, slot (\d+) ---", line)
        if match:
            slot = int(match.group(1))
            continue

        match = re.match(r"\s*empty\s+(-?\d+)\.\.(-?\d+)\s+\((\d+) samples\)", line)
        if match:
            empty = (int(match.group(1)), int(match.group(2)), int(match.group(3)))
            continue

        match = re.match(
            r"\s*(FORWARD|TURN_RIGHT|EMPTY|LOOP_CALL|TURN_LEFT)\b(.*)", line
        )
        if match:
            band = match.group(1)
            numbers = re.search(r"(-?\d+)\.\.(-?\d+)", match.group(2))
            if numbers:
                gap_match = re.search(r"gap\s+(-?\d+)", match.group(2))
                gap = int(gap_match.group(1)) if gap_match else None
                bands[band] = (
                    int(numbers.group(1)),
                    int(numbers.group(2)),
                    gap,
                )
            continue

        match = re.search(
            r"(?:row|/\* slot (\d+) \*/)\s*\{\s*([0-9,\s]+?)\s*\}"
            r"(?:,\s*/\*\s*([^*]+?)\s*\*/)?",
            line,
        )
        if match:
            row_slot = match.group(1)
            values = [int(value) for value in match.group(2).split(",") if value.strip()]
            if len(values) == 6:
                values = values[1:5]
            if len(values) == 4:
                if row_slot is None:
                    row = values
                else:
                    exact_rows[int(row_slot)] = (
                        values,
                        (match.group(3) or "").strip(),
                    )
            continue

        match = re.match(r"\s*(green 4mm|yellow 1mm|red 1mm|blue 4mm)\s+(.*)$", line)
        if match:
            hint = match.group(1)
            for piece_match in re.finditer(
                r"(\d+):(-?\d+)\.\.(-?\d+)", match.group(2)
            ):
                pieces[hint].append(
                    (
                        int(piece_match.group(1)),
                        int(piece_match.group(2)),
                        int(piece_match.group(3)),
                    )
                )

    return {
        "slot": slot,
        "empty": empty,
        "bands": bands,
        "row": row,
        "exact_rows": exact_rows,
        "pieces": pieces,
    }


def parse_header_rows(path: Path) -> dict:
    if not path.exists():
        return {}

    rows = {}
    text = path.read_text()
    for match in re.finditer(
        r"/\*\s*slot\s+(\d+)\s*\*/\s*\{\s*([0-9,\s]+?)\s*\}", text
    ):
        slot = int(match.group(1))
        values = [int(value) for value in match.group(2).split(",") if value.strip()]
        if len(values) == 6:
            values = values[1:5]
        if len(values) == 4:
            rows[slot] = values
    return rows


def measured_bounds(data: dict) -> dict | None:
    bands = data["bands"]
    if not all(band in bands for band in BAND_ORDER):
        return None

    empty = data["empty"]
    if empty is None:
        empty = (bands["EMPTY"][0], bands["EMPTY"][1], None)

    return {
        "forward": (bands["FORWARD"][0], bands["FORWARD"][1]),
        "yellow": (bands["TURN_RIGHT"][0], bands["TURN_RIGHT"][1]),
        "empty": (empty[0], empty[1]),
        "red": (bands["LOOP_CALL"][0], bands["LOOP_CALL"][1]),
        "blue": (bands["TURN_LEFT"][0], bands["TURN_LEFT"][1]),
    }


def computed_row(bounds: dict) -> list[int]:
    return [
        round5((bounds["forward"][1] + bounds["yellow"][0]) // 2),
        round5((bounds["yellow"][1] + bounds["empty"][0]) // 2),
        round5((bounds["empty"][1] + bounds["red"][0]) // 2),
        round5((bounds["red"][1] + bounds["blue"][0]) // 2),
    ]


def gaps(bounds: dict) -> list[tuple[str, int]]:
    return [
        ("FORWARD/TURN_RIGHT", bounds["yellow"][0] - bounds["forward"][1]),
        ("TURN_RIGHT/EMPTY", bounds["empty"][0] - bounds["yellow"][1]),
        ("EMPTY/LOOP_CALL", bounds["red"][0] - bounds["empty"][1]),
        ("LOOP_CALL/TURN_LEFT", bounds["blue"][0] - bounds["red"][1]),
    ]


def row_margins(row: list[int], bounds: dict) -> list[dict]:
    pairs = [
        ("b1 FORWARD/TURN_RIGHT", row[0], bounds["forward"][1], bounds["yellow"][0]),
        ("b2 TURN_RIGHT/EMPTY", row[1], bounds["yellow"][1], bounds["empty"][0]),
        ("b3 EMPTY/LOOP_CALL", row[2], bounds["empty"][1], bounds["red"][0]),
        ("b4 LOOP_CALL/TURN_LEFT", row[3], bounds["red"][1], bounds["blue"][0]),
    ]
    return [
        {
            "name": name,
            "boundary": boundary,
            "below_value": lower,
            "above_value": upper,
            "below": boundary - lower,
            "above": upper - boundary,
        }
        for name, boundary, lower, upper in pairs
    ]


def extreme_piece(pieces: list[tuple[int, int, int]], which: str):
    if not pieces:
        return None
    return max(pieces, key=lambda piece: piece[2]) if which == "max" else min(
        pieces, key=lambda piece: piece[1]
    )


def next_extreme(pieces: list[tuple[int, int, int]], which: str):
    if len(pieces) < 2:
        return None
    key = (lambda piece: piece[2]) if which == "max" else (lambda piece: piece[1])
    ordered = sorted(pieces, key=key, reverse=(which == "max"))
    return ordered[1]


def print_margins(margins: list[dict]) -> None:
    for margin in margins:
        print(
            f"  {margin['name']:<24} b={margin['boundary']:<5} "
            f"below {margin['below_value']:<5} {margin['below']:+5}  "
            f"above {margin['above_value']:<5} {margin['above']:+5}"
        )


def overall_min_margin(margins: list[dict]) -> int:
    return min(min(margin["below"], margin["above"]) for margin in margins)


def piece_delta(pieces: list[tuple[int, int, int]], which: str, value: int) -> int:
    """Distance from the type median: positive means beyond it.

    For a maximum, positive is above the median. For a minimum, positive is
    below the median, so the caller reads the sign the same way for both.
    """
    if not pieces:
        return 0
    if which == "max":
        median = statistics.median(piece[2] for piece in pieces)
        return int(value - median)
    median = statistics.median(piece[1] for piece in pieces)
    return int(median - value)


def format_delta(delta: int, which: str, hint: str) -> str:
    if which == "max":
        side = "above" if delta >= 0 else "below"
    else:
        side = "below" if delta >= 0 else "above"
    return f"{abs(delta)} {side} the {hint} median"


def read_clipboard() -> str:
    commands = [
        ["wl-paste", "--no-newline"],
        ["xclip", "-selection", "clipboard", "-o"],
        ["xsel", "--clipboard", "--output"],
    ]
    for command in commands:
        try:
            result = subprocess.run(
                command, capture_output=True, text=True, check=True
            )
            return result.stdout
        except (FileNotFoundError, subprocess.CalledProcessError):
            continue
    raise RuntimeError("no clipboard command found (wl-paste, xclip or xsel)")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Analyse a T-command slot report and compare it with the compiled row.",
        epilog=(
            "Input: one slot report, from '--- BEGIN TUNE REPORT ---' to "
            "'--- END TUNE REPORT ---'.\n"
            "Without the markers, use the lines from '--- TUNE, slot N ---' "
            "through 'redo a type...'.\n\n"
            "Examples:\n"
            "  python3 tools/tune_report.py slot12.txt\n"
            "  python3 tools/tune_report.py --clipboard\n"
            "  xclip -o | python3 tools/tune_report.py\n"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "report",
        nargs="?",
        type=argparse.FileType("r"),
        default=sys.stdin,
        help="report file (default: stdin)",
    )
    parser.add_argument(
        "--header",
        type=Path,
        default=DEFAULT_HEADER,
        help=f"threshold header (default: {DEFAULT_HEADER})",
    )
    parser.add_argument(
        "--outlier",
        type=int,
        default=200,
        help="flag a piece when its min or max differs from the median by this many counts",
    )
    parser.add_argument(
        "--clipboard",
        action="store_true",
        help="read the report from the clipboard instead of a file or stdin",
    )
    args = parser.parse_args()

    if args.clipboard:
        try:
            text = read_clipboard()
        except RuntimeError as error:
            print(error, file=sys.stderr)
            return 1
    else:
        text = args.report.read()
    data = parse_report(text)
    if data["slot"] is None:
        print("No '--- TUNE, slot N ---' header found.", file=sys.stderr)
        return 1

    bounds = measured_bounds(data)
    if bounds is None:
        print("The report does not contain all five bands.", file=sys.stderr)
        return 1

    slot = data["slot"]
    print(f"Slot {slot}")
    empty = data["empty"]
    if empty is not None:
        print(f"empty {empty[0]}..{empty[1]} ({empty[2]} samples)")
    print()

    print("Band gaps:")
    for name, gap in gaps(bounds):
        print(f"  {name:<24} {gap:+5}")
    measured_min_gap = min(gap for _, gap in gaps(bounds))
    print()

    exact = data["exact_rows"].get(slot)
    exact_values, exact_comment = exact if exact is not None else (None, "")
    generated_row = data["row"]
    row_is_generated = generated_row is not None
    if not row_is_generated and exact_values is not None:
        if "tuned" in exact_comment and "compiled" not in exact_comment:
            generated_row = exact_values
            row_is_generated = True

    if generated_row is None:
        generated_row = computed_row(bounds)
        print("No valid row in the report; computed from the measured bands:")
    else:
        print("Row in the report:")

    margins = row_margins(generated_row, bounds)
    print(f"  {generated_row}")
    print_margins(margins)
    tightest = min(margins, key=lambda margin: min(margin["below"], margin["above"]))
    print(
        f"  tightest: {tightest['name']} with "
        f"{tightest['below']}/{tightest['above']} counts"
    )
    print()

    print("Extreme pieces:")
    for margin in margins:
        print(f"  {margin['name']}: ", end="")
        if margin["name"].startswith("b1"):
            lower, upper = "green 4mm", "yellow 1mm"
        elif margin["name"].startswith("b2"):
            lower, upper = "yellow 1mm", None
        elif margin["name"].startswith("b3"):
            lower, upper = None, "red 1mm"
        else:
            lower, upper = "red 1mm", "blue 4mm"

        if lower is None:
            print(f"empty max {margin['below_value']}", end="")
        else:
            piece = extreme_piece(data["pieces"].get(lower, []), "max")
            if piece is not None:
                print(
                    f"{lower} max {piece[2]} ({lower} {piece[0]}/5)", end=""
                )
            else:
                print(f"{lower} max {margin['below_value']}", end="")
        print("  |  ", end="")
        if upper is None:
            print(f"empty min {margin['above_value']}")
        else:
            piece = extreme_piece(data["pieces"].get(upper, []), "min")
            if piece is not None:
                print(f"{upper} min {piece[1]} ({upper} {piece[0]}/5)")
            else:
                print(f"{upper} min {margin['above_value']}")
    print()

    tightest_name = tightest["name"]
    if tightest_name.startswith("b1"):
        lower_hint, upper_hint = "green 4mm", "yellow 1mm"
    elif tightest_name.startswith("b2"):
        lower_hint, upper_hint = "yellow 1mm", None
    elif tightest_name.startswith("b3"):
        lower_hint, upper_hint = None, "red 1mm"
    else:
        lower_hint, upper_hint = "red 1mm", "blue 4mm"

    lower_piece = (
        extreme_piece(data["pieces"].get(lower_hint, []), "max")
        if lower_hint is not None
        else None
    )
    upper_piece = (
        extreme_piece(data["pieces"].get(upper_hint, []), "min")
        if upper_hint is not None
        else None
    )
    next_lower = (
        next_extreme(data["pieces"].get(lower_hint, []), "max")
        if lower_hint is not None
        else None
    )
    next_upper = (
        next_extreme(data["pieces"].get(upper_hint, []), "min")
        if upper_hint is not None
        else None
    )

    if lower_piece is not None or upper_piece is not None:
        print(f"Next gap on {tightest_name} if one extreme is excluded:")
        if lower_piece is not None and upper_piece is not None:
            if next_lower is not None:
                print(
                    f"  {lower_hint} {lower_piece[0]}/5 excluded: "
                    f"{upper_piece[1]} - {next_lower[2]} = "
                    f"{upper_piece[1] - next_lower[2]}"
                )
            if next_upper is not None:
                print(
                    f"  {upper_hint} {upper_piece[0]}/5 excluded: "
                    f"{next_upper[1]} - {lower_piece[2]} = "
                    f"{next_upper[1] - lower_piece[2]}"
                )
            if next_lower is not None and next_upper is not None:
                print(
                    f"  both excluded: {next_upper[1]} - {next_lower[2]} = "
                    f"{next_upper[1] - next_lower[2]}"
                )
        elif lower_piece is not None and next_lower is not None:
            upper_value = tightest["above_value"]
            print(
                f"  {lower_hint} {lower_piece[0]}/5 excluded: "
                f"{upper_value} - {next_lower[2]} = {upper_value - next_lower[2]}"
            )
        elif upper_piece is not None and next_upper is not None:
            lower_value = tightest["below_value"]
            print(
                f"  {upper_hint} {upper_piece[0]}/5 excluded: "
                f"{next_upper[1]} - {lower_value} = {next_upper[1] - lower_value}"
            )
        print()

    if margins and min(
        min(margin["below"], margin["above"]) for margin in margins
    ) < 0:
        print("Overlap: no threshold can separate the two bands.")
    print()

    print(f"Outliers vs the median of the five pieces (>= {args.outlier} counts):")
    found_outlier = False
    for hint in ["green 4mm", "yellow 1mm", "red 1mm", "blue 4mm"]:
        values = data["pieces"].get(hint, [])
        if len(values) < 2:
            continue
        median_min = statistics.median(piece[1] for piece in values)
        median_max = statistics.median(piece[2] for piece in values)
        for number, low, high in values:
            min_delta = median_min - low
            max_delta = high - median_max
            if abs(min_delta) >= args.outlier or abs(max_delta) >= args.outlier:
                found_outlier = True
                print(
                    f"  {hint:<10} {number}/5: {low}..{high}  "
                    f"min {min_delta:+5}  max {max_delta:+5}"
                )
    if not found_outlier:
        print("  none")
    print()

    header_rows = parse_header_rows(args.header)
    header_compiled = header_rows.get(slot)
    report_compiled = None
    if exact_values is not None and "compiled" in exact_comment:
        report_compiled = exact_values
    compiled = report_compiled if report_compiled is not None else header_compiled
    if compiled is not None:
        if row_is_generated and compiled == generated_row:
            print(
                f"Compiled row in {args.header.name} already matches this report."
            )
            print()
        else:
            print(
                "Compiled row kept in the report:"
                if report_compiled is not None
                else "Compiled row:"
            )
            print(f"  {compiled}")
            compiled_margins = row_margins(compiled, bounds)
            print_margins(compiled_margins)
            misclassified = []
            for margin in compiled_margins:
                if margin["below"] < 0:
                    misclassified.append(
                        f"  {margin['name']}: boundary {margin['boundary']} is below "
                        f"the lower piece at {margin['below_value']}"
                    )
                if margin["above"] < 0:
                    misclassified.append(
                        f"  {margin['name']}: boundary {margin['boundary']} is above "
                        f"the upper piece at {margin['above_value']}"
                    )
            if misclassified:
                print("  the compiled row would misclassify:")
                for line in misclassified:
                    print(line)
            print(
                f"  compiled minimum margin: "
                f"{overall_min_margin(compiled_margins)} counts"
            )
            print(
                f"  report minimum margin: "
                f"{overall_min_margin(margins)} counts"
            )
            print()
    elif args.header.exists():
        print(f"No compiled row for slot {slot} in {args.header}.")
        print()

    needs_fix = measured_min_gap <= 0
    tight = overall_min_margin(margins) < 100
    if needs_fix:
        print("Verdict: overlap, no valid row. Redo or replace the extreme pieces.")
    elif tight:
        print(
            f"Verdict: row valid but tight, minimum margin "
            f"{overall_min_margin(margins)} counts."
        )
    else:
        print(
            f"Verdict: row good, minimum margin "
            f"{overall_min_margin(margins)} counts."
        )

    print("Action:")
    if needs_fix or tight:
        if lower_piece is not None:
            margin = tightest["below"]
            delta = piece_delta(
                data["pieces"].get(lower_hint, []), "max", lower_piece[2]
            )
            print(
                f"  redo {lower_hint} (key {KEY_BY_TYPE[lower_hint]}): "
                f"piece {lower_piece[0]}/5 sets the maximum {lower_piece[2]}, "
                f"margin {margin}, {format_delta(delta, 'max', lower_hint)}"
            )
        if upper_piece is not None:
            margin = tightest["above"]
            delta = piece_delta(
                data["pieces"].get(upper_hint, []), "min", upper_piece[1]
            )
            print(
                f"  redo {upper_hint} (key {KEY_BY_TYPE[upper_hint]}): "
                f"piece {upper_piece[0]}/5 sets the minimum {upper_piece[1]}, "
                f"margin {margin}, {format_delta(delta, 'min', upper_hint)}"
            )
        if lower_piece is None or upper_piece is None:
            print(
                "  the empty side has no piece; check the slot if the piece side looks normal"
            )
        else:
            lower_delta = piece_delta(
                data["pieces"].get(lower_hint, []), "max", lower_piece[2]
            )
            upper_delta = piece_delta(
                data["pieces"].get(upper_hint, []), "min", upper_piece[1]
            )
            if abs(lower_delta) < args.outlier and abs(upper_delta) < args.outlier:
                print(
                    "  both pieces are within their type spread: the slot is structurally tight"
                )
    else:
        print("  none; the row is good.")
        optional = []
        if lower_piece is not None:
            delta = piece_delta(
                data["pieces"].get(lower_hint, []), "max", lower_piece[2]
            )
            if abs(delta) >= args.outlier:
                optional.append(
                    f"{lower_hint} {lower_piece[0]}/5 "
                    f"(max {lower_piece[2]}, "
                    f"{format_delta(delta, 'max', lower_hint)})"
                )
        if upper_piece is not None:
            delta = piece_delta(
                data["pieces"].get(upper_hint, []), "min", upper_piece[1]
            )
            if abs(delta) >= args.outlier:
                optional.append(
                    f"{upper_hint} {upper_piece[0]}/5 "
                    f"(min {upper_piece[1]}, "
                    f"{format_delta(delta, 'min', upper_hint)})"
                )
        if optional:
            print("  optional for more margin: " + "; ".join(optional))
    print()

    if needs_fix:
        print("No line to paste; the compiled row is kept.")
    else:
        print("Line for the header:")
        print(
            f"  /* slot {slot} */ "
            f"{{ {', '.join(str(value) for value in generated_row)} }},"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
