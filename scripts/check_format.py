#!/usr/bin/env python3
"""Check tracked C++ files, or only added lines relative to a base commit."""
import argparse
import os
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]
VERSION = "18.1.4"


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT)


def candidates(base):
    paths = git("ls-files", "-z", "--", "*.cc", "*.h")
    for raw in sorted(set(paths.split(b"\0")) - {b""}):
        name = os.fsdecode(raw)
        if not (ROOT / name).is_file():
            continue
        ranges = []
        if base:
            patch = git("diff", "--no-ext-diff", "--no-color", "-U0", base, "--", name)
            for start, size in re.findall(rb"^@@ -[0-9,]+ \+(\d+)(?:,(\d+))? @@", patch, re.M):
                if size != b"0":
                    ranges.append(f"--lines={int(start)}:{int(start) + int(size or 1) - 1}")
            if not ranges:
                continue
        yield name, ranges


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--since", metavar="REV", help="check only lines added since REV")
    parser.add_argument("--formatter", default="clang-format")
    opts = parser.parse_args()
    version = subprocess.check_output([opts.formatter, "--version"], text=True)
    if not re.search(r"\bversion " + re.escape(VERSION) + r"(?:\s|$)", version):
        parser.error(f"expected clang-format {VERSION}, got {version.strip()}")
    total = failed = 0
    for name, ranges in candidates(opts.since):
        args = [opts.formatter, "--dry-run", "--Werror", *ranges, name]
        total += 1
        failed += subprocess.run(args, cwd=ROOT).returncode != 0
    print(f"clang-format {VERSION}: {failed} failed / {total} checked")
    return int(failed > 0)


if __name__ == "__main__":
    raise SystemExit(main())
