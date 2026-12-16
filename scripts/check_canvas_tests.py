#!/usr/bin/env python3
"""Check a built single-config Ninja tree before running its full Qt suite."""

import argparse
import json
import os
from pathlib import Path
import subprocess


# A larger L0 suite must never mask a missing UI/configuration test.
UI_SCALES = {}
UI_ARGUMENTS = {
    "qt.ui_interactions": [],
    "qt.ui_interactions_hidpi": ["--hidpi=on"],
    "qt.ui_annotation_links": ["--annotation-links-only"],
    "qt.ui_quick_insert": ["--quick-insert-only"],
    "qt.ui_subsystem_port_move": ["--subsystem-port-move-only"],
    "qt.ui_project_sessions": ["--project-sessions-only"],
    **{f"qt.ui_group_{name}": [f"--group={name}"]
       for name in ("interactions", "layout_power", "batches12", "batch3")},
}
for group in ("marquee", "icons"):
    for scale in (1, 2):
        case = f"qt.ui_{group}_{scale}x"
        UI_ARGUMENTS[case] = ["--hidpi=on", f"--{group}-only"]
        UI_SCALES[case] = f"QT_SCALE_FACTOR={scale}"

REQUIRED = {
    *UI_ARGUMENTS,
    "canvas.config.CanvasThemeConfig.json",
    "canvas.config.InteractionConfig.json",
    "canvas.core",
    "canvas.visual_golden",
    "repo.redlines",
    "repo.compiled_layers",
    "repo.engineering",
    "repo.core_registration",
}


def check_tests(tests):
    missing = REQUIRED.copy()
    for test in tests:
        name = test["name"]
        if name not in REQUIRED:
            continue
        if name not in missing:
            raise ValueError(f"Duplicate CTest entry: {name}")
        missing.remove(name)
        props = {p["name"]: p["value"] for p in test["properties"]}
        if props.get("DISABLED") or not test.get("command"):
            raise ValueError(f"Disabled test or missing executable: {name}")
        if name in UI_ARGUMENTS:
            binary, *args = test["command"]
            if Path(binary).stem != "test_canvas_ui" or args != UI_ARGUMENTS[name]:
                raise ValueError(f"Unexpected UI command: {name}")
            env = props.get("ENVIRONMENT", [])
            if "QT_QPA_PLATFORM=offscreen" not in env:
                raise ValueError(f"Missing offscreen platform: {name}")
            if name in UI_SCALES and UI_SCALES[name] not in env:
                raise ValueError(f"Missing requested scale: {name}")
    if missing:
        raise ValueError(f"Missing CTest entries: {', '.join(sorted(missing))}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    args = parser.parse_args()
    suffix = ".exe" if os.name == "nt" else ""
    for target in ("apps/canvas_app/canvas_app", "test_canvas_core",
                   "test_visual_golden", "test_canvas_ui", "bench_canvas_smoke"):
        binary = args.build / (target + suffix)
        if not binary.is_file() or not os.access(binary, os.X_OK):
            parser.error(f"Missing executable: {binary}")
    listing = subprocess.check_output(["ctest", "--show-only=json-v1"], cwd=args.build)
    try:
        check_tests(json.loads(listing)["tests"])
    except ValueError as error:
        parser.error(str(error))
    print(f"Canvas targets built; all {len(REQUIRED)} required CTest entries enabled.")


if __name__ == "__main__":
    main()
