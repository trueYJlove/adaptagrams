#!/usr/bin/env python3
"""Check tracked C++ files, or only added lines relative to a base commit."""
import argparse
import os
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
VERSION = "18.1.4"


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT)


def candidates(base):
    if base:
        # One inventory query, then a zero-context diff only for changed files.
        # Disabling renames checks the entire destination of a move into C++.
        paths = git("diff", "--no-ext-diff", "--no-renames", "--name-only",
                    "--diff-filter=ACMRT", "-z", base, "--", "*.cc", "*.h")
    else:
        paths = git("ls-files", "-z", "--", "*.cc", "*.h")
    for raw in sorted(set(paths.split(b"\0")) - {b""}):
        name = os.fsdecode(raw)
        if not (ROOT / name).is_file():
            continue
        ranges = []
        if base:
            patch = git("--literal-pathspecs", "diff", "--no-ext-diff", "--no-renames",
                        "--no-color", "-U0", base, "--", name)
            for start, size in re.findall(rb"^@@ -[0-9,]+ \+(\d+)(?:,(\d+))? @@", patch, re.M):
                if size != b"0":
                    ranges.append(f"--lines={int(start)}:{int(start) + int(size or 1) - 1}")
            if not ranges:
                continue
        yield name, ranges


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--since", metavar="REV", help="check only lines added since REV")
    parser.add_argument("--formatter", default="clang-format")
    parser.add_argument("--summary", action="store_true",
                        help="show only the first diagnostic per failing file")
    opts = parser.parse_args(argv)
    if opts.since is not None and (not opts.since or opts.since.startswith("-")):
        parser.error("--since expects a revision")
    try:
        files = list(candidates(opts.since))
        if opts.since and not files:
            print(f"No tracked C++ additions or modifications since {opts.since}")
            return 0
        version = subprocess.check_output([opts.formatter, "--version"], text=True)
    except (OSError, subprocess.CalledProcessError) as error:
        parser.error(str(error))
    if not re.search(r"\bversion " + re.escape(VERSION) + r"(?:\s|$)", version):
        parser.error(f"expected clang-format {VERSION}, got {version.strip()}")
    failed = 0
    for name, ranges in files:
        args = [opts.formatter, "--dry-run", "--Werror", *ranges, "--", name]
        result = subprocess.run(args, cwd=ROOT, capture_output=opts.summary)
        if result.returncode:
            failed += 1
            if opts.summary:
                errors = result.stderr.decode(errors="replace").splitlines()
                print(errors[0] if errors else f"{name}: formatter exited {result.returncode}",
                      file=sys.stderr)
    print(f"clang-format {VERSION}: {failed} failed / {len(files)} checked")
    return int(failed > 0)


if __name__ == "__main__":
    raise SystemExit(main())
