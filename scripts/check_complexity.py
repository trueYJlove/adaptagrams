#!/usr/bin/env python3
"""Incremental cyclomatic-complexity ratchet gate for production C++ files.

Policy:
  - New functions in include/, src/, modules/, apps/ must stay at CCN <= max_ccn.
  - Existing functions at or below max_ccn must not grow past max_ccn.
  - Existing functions already above max_ccn must not increase their CCN.
  - Intentional exceptions require `// complexity-ok: <reason>` on the line
    immediately above the function definition (or on the definition line).

Requires `lizard` (pinned in CI to 1.26.1) when analyzing C++ source text.
"""

import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
PROD_DIRS = ("include", "src", "modules", "apps")
CPP_EXTS = {".h", ".hpp", ".hh", ".c", ".cc", ".cpp"}
DEFAULT_MAX_CCN = 50
ESCAPE_RE = re.compile(r"//\s*complexity-ok:\s*\S+")


@dataclass(frozen=True)
class FuncMetric:
    name: str
    long_name: str
    ccn: int
    nloc: int
    start_line: int
    end_line: int


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT)


def is_prod_cpp(rel_path):
    p = Path(rel_path)
    return bool(p.parts) and p.parts[0] in PROD_DIRS and p.suffix in CPP_EXTS


def changed_files(base):
    paths = git(
        "diff",
        "--no-ext-diff",
        "--no-renames",
        "--name-only",
        "--diff-filter=ACMRT",
        "-z",
        base,
        "--",
        *PROD_DIRS,
    )
    out = []
    for raw in sorted(set(paths.split(b"\0")) - {b""}):
        name = os.fsdecode(raw)
        if is_prod_cpp(name) and (ROOT / name).is_file():
            out.append(name)
    return out


def tracked_prod_files():
    paths = git("ls-files", "-z", "--", *PROD_DIRS)
    out = []
    for raw in sorted(set(paths.split(b"\0")) - {b""}):
        name = os.fsdecode(raw)
        if is_prod_cpp(name) and (ROOT / name).is_file():
            out.append(name)
    return out


def base_source(base, rel_path):
    res = subprocess.run(
        ["git", "--literal-pathspecs", "show", f"{base}:{rel_path}"],
        cwd=ROOT,
        capture_output=True,
    )
    if res.returncode != 0:
        return None
    return res.stdout.decode("utf-8", errors="replace")


def read_current(rel_path):
    return (ROOT / rel_path).read_text(encoding="utf-8", errors="replace")


def analyze_source(rel_path, source_text):
    try:
        import lizard  # pylint: disable=import-outside-toplevel
    except ImportError as exc:
        raise RuntimeError(
            "lizard is required to run scripts/check_complexity.py "
            "(install with: pip install lizard==1.26.1)"
        ) from exc
    info = lizard.analyze_file.analyze_source_code(rel_path, source_text)
    return [
        FuncMetric(
            name=fn.name,
            long_name=fn.long_name,
            ccn=int(fn.cyclomatic_complexity),
            nloc=int(fn.nloc),
            start_line=int(fn.start_line),
            end_line=int(fn.end_line),
        )
        for fn in info.function_list
    ]


def has_complexity_ok(lines, start_line):
    for idx in (start_line - 1, start_line - 2):
        if 0 <= idx < len(lines) and ESCAPE_RE.search(lines[idx]):
            return True
    return False


def _index_by_occurrence(funcs):
    counts = {}
    indexed = {}
    for fn in funcs:
        occ = counts.get(fn.long_name, 0)
        counts[fn.long_name] = occ + 1
        indexed[(fn.long_name, occ)] = fn
    return indexed


def evaluate_file_ratchet(rel_path, base_funcs, cur_funcs, cur_lines,
                          max_ccn=DEFAULT_MAX_CCN):
    base_index = _index_by_occurrence(base_funcs)
    cur_counts = {}
    violations = []
    for cur in cur_funcs:
        occ = cur_counts.get(cur.long_name, 0)
        cur_counts[cur.long_name] = occ + 1
        if has_complexity_ok(cur_lines, cur.start_line):
            continue
        base = base_index.get((cur.long_name, occ))
        if base is None:
            if cur.ccn > max_ccn:
                violations.append(
                    f"{rel_path}:{cur.start_line}: new function '{cur.name}' "
                    f"has CCN={cur.ccn} (limit {max_ccn})"
                )
        elif base.ccn <= max_ccn and cur.ccn > max_ccn:
            violations.append(
                f"{rel_path}:{cur.start_line}: function '{cur.name}' grew past "
                f"limit (CCN {base.ccn} -> {cur.ccn}, limit {max_ccn})"
            )
        elif base.ccn > max_ccn and cur.ccn > base.ccn:
            violations.append(
                f"{rel_path}:{cur.start_line}: oversized function '{cur.name}' "
                f"increased complexity (CCN {base.ccn} -> {cur.ccn}; must not "
                f"exceed {base.ccn})"
            )
    return violations


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--since",
        metavar="REV",
        help="enforce complexity ratchet on files changed since REV",
    )
    parser.add_argument(
        "--max-ccn",
        type=int,
        default=DEFAULT_MAX_CCN,
        help=f"maximum CCN for new or non-oversized functions (default: {DEFAULT_MAX_CCN})",
    )
    parser.add_argument(
        "--summary",
        action="store_true",
        help="show only up to 20 hotspots/violations",
    )
    opts = parser.parse_args(argv)
    if opts.since is not None and (not opts.since or opts.since.startswith("-")):
        parser.error("--since expects a revision")
    if opts.max_ccn < 1:
        parser.error("--max-ccn must be >= 1")

    try:
        if opts.since:
            files = changed_files(opts.since)
            if not files:
                print(
                    f"No tracked production C++ changes since {opts.since}"
                )
                return 0
            all_violations = []
            for rel_path in files:
                cur_text = read_current(rel_path)
                cur_funcs = analyze_source(rel_path, cur_text)
                b_text = base_source(opts.since, rel_path)
                base_funcs = (
                    analyze_source(rel_path, b_text)
                    if b_text is not None
                    else []
                )
                all_violations.extend(
                    evaluate_file_ratchet(
                        rel_path,
                        base_funcs,
                        cur_funcs,
                        cur_text.splitlines(),
                        opts.max_ccn,
                    )
                )
            shown = all_violations[:20] if opts.summary else all_violations
            for line in shown:
                print(line, file=sys.stderr)
            print(
                f"complexity ratchet (max CCN {opts.max_ccn}): "
                f"{len(all_violations)} failed / {len(files)} files checked"
            )
            return int(bool(all_violations))

        files = tracked_prod_files()
        hotspots = []
        for rel_path in files:
            cur_funcs = analyze_source(rel_path, read_current(rel_path))
            for fn in cur_funcs:
                if fn.ccn >= opts.max_ccn:
                    hotspots.append((fn.ccn, fn.nloc, rel_path, fn.start_line, fn.name))
        hotspots.sort(reverse=True)
        shown = hotspots[:20] if opts.summary else hotspots
        for ccn, nloc, rel_path, start_line, name in shown:
            print(f"{rel_path}:{start_line}: {name} CCN={ccn} NLOC={nloc}")
        print(
            f"complexity audit (CCN >= {opts.max_ccn}): "
            f"{len(hotspots)} hotspots / {len(files)} files scanned"
        )
        return 0
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
