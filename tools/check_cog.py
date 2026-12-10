#!/usr/bin/env python3
"""
Check that cog-generated regions match what their cog snippets produce.

Fails when a generated region was edited by hand, or when a snippet was changed
without regenerating. Whitespace is ignored, so re-wrapping done by
ament_uncrustify (which also breaks the cog checksum) is not an error.

Run from the repository root:

    uv run --project tools python tools/check_cog.py [files...]

Fix a reported file with `mr-cog -cr <file>`; if cog refuses because of the
checksum, delete the `(sum: ...)` suffix of its `[[[end]]]` lines first.
"""

import pathlib
import re
import subprocess
import sys

from cogapp import Cog

COG_MARKER = "[[[cog"
SKIP_SUFFIXES = {".md"}
SKIP_NAMES = {"cogall.sh", "check_cog.py"}
CHECKSUM_RE = re.compile(r"(\[\[\[end\]\]\]) \(sum: [^)]*\)")
WHITESPACE_RE = re.compile(r"\s+")


def tracked_cog_files() -> list[pathlib.Path]:
    out = subprocess.run(
        ["git", "grep", "-lF", COG_MARKER],
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    paths = (pathlib.Path(line) for line in out.splitlines())
    return sorted(
        p for p in paths if p.suffix not in SKIP_SUFFIXES and p.name not in SKIP_NAMES
    )


def normalize(text: str) -> str:
    return WHITESPACE_RE.sub("", CHECKSUM_RE.sub(r"\1", text))


def is_fresh(cog: Cog, path: pathlib.Path) -> bool:
    current = CHECKSUM_RE.sub(r"\1", path.read_text())
    # fname keeps cog.inFile pointing at the real file: snippets resolve paths from it.
    regenerated = cog.process_string(current, fname=str(path))
    return normalize(current) == normalize(regenerated)


def main() -> int:
    files = [pathlib.Path(a) for a in sys.argv[1:]] or tracked_cog_files()
    stale = []
    # One instance for all files: snippet helpers keep a reference to its `cog` module.
    cog = Cog()
    for path in files:
        try:
            if not is_fresh(cog, path):
                stale.append(f"{path}: generated region differs from cog output")
        except Exception as ex:  # a broken snippet is a failure, not a crash
            stale.append(f"{path}: cog failed: {ex}")

    for line in stale:
        print(line, file=sys.stderr)
    if stale:
        print(
            "\nEdit the cog snippet, not its output, then run: mr-cog -cr <file>",
            file=sys.stderr,
        )
        return 1

    print(f"cog: {len(files)} files up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
