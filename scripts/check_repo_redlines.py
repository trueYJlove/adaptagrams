#!/usr/bin/env python3
"""Static compliance gate for Qt 5.12.11 API redlines, brand-neutrality, and DAG."""

from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parent.parent
SCAN_DIRS = ("include", "src", "modules", "apps", "config", "tests",
             "docs", "scripts")
IGNORE_DIRS = {".git", "__pycache__"}
IGNORE_FILE_SUFFIXES = ("_plan.md", "_review.md", "_results.md")

BANNED_BRAND = bytes([115, 105, 109, 117, 108, 105, 110, 107]).decode("ascii")
BANNED_BRAND_RE = re.compile(BANNED_BRAND, re.IGNORECASE)

QT512_REDLINES = [
    ("QWheelEvent::position()",
     re.compile(r"(?:wheel|event|ev|e)\s*(?:\.|->)\s*position\s*\(")),
    ("QMouseEvent::position()",
     re.compile(r"\bQ(?:Mouse|Wheel)Event\b[^;\n]*\bposition\s*\(")),
    ("enterEvent(QEnterEvent*)",
     re.compile(r"\benterEvent\s*\(\s*QEnterEvent\b")),
    ("Qt::SkipEmptyParts", re.compile(r"\bQt::SkipEmptyParts\b")),
    ("Qt::endl", re.compile(r"\bQt::endl\b")),
    ("setHighDpiScaleFactorRoundingPolicy",
     re.compile(r"\bsetHighDpiScaleFactorRoundingPolicy\b")),
    ("QGraphicsDropShadowEffect",
     re.compile(r"\bQGraphicsDropShadowEffect\b")),
    ("QGradient::ObjectMode", re.compile(r"\bQGradient::ObjectMode\b")),
    ("QOpenGLWidget", re.compile(r"\bQOpenGLWidget\b")),
    ("QFontMetrics::width()",
     re.compile(r"\bQFontMetricsF?\s*\([^)]*\)\s*\.\s*width\s*\(|\b(?:fm|metrics|font_metrics)\s*\.\s*width\s*\(")),
    ("QWidget::screen()",
     re.compile(r"\bQWidget::screen\s*\(")),
]

CPP_EXTS = {".h", ".hpp", ".hh", ".c", ".cc", ".cpp"}
TEXT_EXTS = CPP_EXTS | {".txt", ".cmake", ".json", ".py", ".md", ".yml", ".yaml"}

CORE_FORBIDDEN_INC = re.compile(
    r"#\s*include\s*<\s*(?:QWidget|QPainter|QPixmap|QImage|QGui|QApplication|"
    r"QtWidgets|QtGui|QScreen|QWindow|QCursor|QFontMetrics)"
)
RENDER_FORBIDDEN_INC = re.compile(
    r"#\s*include\s*<\s*(?:QWidget|QApplication|QtWidgets)"
)
ROUTER_FORBIDDEN_INC = re.compile(r"#\s*include\s*<\s*Q")


def is_ignored(rel: Path) -> bool:
  for part in rel.parts:
    if part in IGNORE_DIRS or part.startswith("build") or part.startswith("out"):
      return True
  name = rel.name
  return any(name.endswith(suf) for suf in IGNORE_FILE_SUFFIXES)


def main() -> int:
  violations = []
  scanned = 0

  for top in SCAN_DIRS:
    base = ROOT / top
    if not base.exists():
      continue
    for path in sorted(base.rglob("*")):
      if not path.is_file():
        continue
      rel = path.relative_to(ROOT)
      if is_ignored(rel):
        continue
      scanned += 1
      rel_posix = rel.as_posix()

      # Check filename brand-neutrality.
      if BANNED_BRAND_RE.search(rel_posix):
        violations.append(f"{rel_posix}: filename violates brand-neutrality")

      if path.suffix.lower() not in TEXT_EXTS:
        continue

      try:
        text = path.read_text(encoding="utf-8")
      except UnicodeDecodeError:
        continue

      for lineno, line in enumerate(text.splitlines(), 1):
        # Brand-neutrality check on all text files.
        if BANNED_BRAND_RE.search(line):
          violations.append(
              f"{rel_posix}:{lineno}: forbidden external brand token found")

        if path.suffix.lower() not in CPP_EXTS:
          continue

        # Qt 5.12.11 API & rendering redline checks.
        for label, rx in QT512_REDLINES:
          if rx.search(line):
            violations.append(
                f"{rel_posix}:{lineno}: forbidden Qt API / pattern [{label}]")

        # Layer dependency DAG checks.
        if rel_posix.startswith("include/localroute/") or rel_posix.startswith(
            "src/"):
          if ROUTER_FORBIDDEN_INC.search(line):
            violations.append(
                f"{rel_posix}:{lineno}: L0 local_router must have zero Qt includes")
        elif rel_posix.startswith("modules/canvas_core/"):
          if CORE_FORBIDDEN_INC.search(line):
            violations.append(
                f"{rel_posix}:{lineno}: L1 canvas_core cannot include QtGui/QtWidgets")
        elif rel_posix.startswith("modules/canvas_render/") or rel_posix.startswith(
            "modules/canvas_interaction/"):
          if RENDER_FORBIDDEN_INC.search(line):
            violations.append(
                f"{rel_posix}:{lineno}: L2 module cannot include QtWidgets")


  # Phase-0 DAG redline: production CMake targets must never include tests/.
  for cmake_rel in ("modules", "apps"):
    cmake_base = ROOT / cmake_rel
    if not cmake_base.exists():
      continue
    for cmake_path in sorted(cmake_base.rglob("CMakeLists.txt")):
      cm_rel = cmake_path.relative_to(ROOT).as_posix()
      for lineno, line in enumerate(
          cmake_path.read_text(encoding="utf-8").splitlines(), 1):
        if "PROJECT_SOURCE_DIR}/tests" in line or "CMAKE_SOURCE_DIR}/tests" in line:
          violations.append(
              f"{cm_rel}:{lineno}: production CMakeLists.txt must not include tests/")

  # Phase-3 P0-12 zero-hook gate: production widget headers must contain
  # zero test-only StepSmoke*/*ForTest hooks (migrated to CanvasTestPeer).
  hook_re = re.compile(r"\b(?:StepSmoke\w*|\w+ForTest)\s*\(")
  hook_baseline = 0
  hook_total = 0
  for hrel in ("modules/canvas_widgets/canvas_widget.h",
               "modules/canvas_widgets/main_window.h"):
    hp = ROOT / hrel
    if hp.exists():
      hook_total += len(hook_re.findall(hp.read_text(encoding="utf-8")))
  if hook_total > hook_baseline:
    violations.append(
        f"P0-12 freeze gate: production test hooks grew to {hook_total} "
        f"(baseline limit={hook_baseline})")

  if violations:
    for v in violations:
      print(f"REDLINE_FAIL: {v}", file=sys.stderr)
    print(f"REPO_REDLINES_FAIL violations={len(violations)} files={scanned}",
          file=sys.stderr)
    return 1

  print(f"REPO_REDLINES_PASS files={scanned}")
  return 0


if __name__ == "__main__":
  sys.exit(main())
