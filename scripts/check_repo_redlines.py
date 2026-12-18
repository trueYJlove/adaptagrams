#!/usr/bin/env python3
"""Static compliance gate for Qt 5.12.11 API redlines, brand-neutrality, and DAG."""

import argparse
from pathlib import Path
import posixpath
import subprocess
import re
import sys

ROOT = Path(__file__).resolve().parent.parent
SCAN_DIRS = ("include", "src", "modules", "apps", "config", "tests",
             "docs", "scripts", ".github")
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
    r"#\s*include\s*[<\"]\s*(?:QWidget|QPainter|QPixmap|QImage|QGui|QApplication|QColor|QFont|"
    r"QtWidgets|QtGui|QScreen|QWindow|QCursor|QFontMetrics)"
)
RENDER_FORBIDDEN_INC = re.compile(
    r"#\s*include\s*[<\"]\s*(?:QWidget|QApplication|QtWidgets|QDialog|QMainWindow|QPushButton)"
)
ROUTER_FORBIDDEN_INC = re.compile(r"#\s*include\s*[<\"]\s*Q")


# Direct project edges and permitted external packages. Reject unrecognised
# intermediary targets too: a helper must not smuggle a UI dependency into L0.
LINKS = {
    "local_router": {"Threads::Threads"},
    "canvas_core": {"local_router", "Qt5::Core"},
    "canvas_render": {"canvas_core", "Qt5::Gui"},
    "canvas_widgets": {"local_router", "canvas_core", "canvas_render",
                       "Qt5::Widgets", "Qt5::Svg"},
    "canvas_app": {"canvas_widgets", "Qt5::WinMain"},
}
LAYERS = {name: i for i, name in enumerate(LINKS)}
SOURCE_LAYERS = {"include/": 0, "src/": 0, "modules/canvas_core/": 1,
                 "modules/canvas_render/": 2, "modules/canvas_widgets/": 3,
                 "apps/canvas_app/": 4, "tests/": 5}
INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]([^">]+)[">]')
WIDGET_HEADERS = {p.name for p in (ROOT / "modules/canvas_widgets").glob("*.h")}


def source_layer(path):
  return next((n for prefix, n in SOURCE_LAYERS.items()
               if path.startswith(prefix)), None)


def reverse_include(rel, line):
  layer = source_layer(rel)
  match = INCLUDE.match(line)
  if layer is None or layer >= 5 or not match:
    return False
  header = match[1].replace("\\", "/")
  resolved = posixpath.normpath(posixpath.join(posixpath.dirname(rel), header))
  target = source_layer(resolved)
  if not (ROOT / resolved).is_file():
    target = source_layer(posixpath.normpath(header))
    if header.startswith("canvas/core/"):
      target = 1
    elif header.startswith("canvas/render/"):
      target = 2
    elif header in WIDGET_HEADERS:
      target = 3
    elif "tests" in header.split("/"):
      target = 5
  return target is not None and target > layer


def project_layer(path):
  try:
    rel = Path(posixpath.normpath(path.as_posix())).relative_to(ROOT)
  except ValueError:
    return None
  # Include directories may refer to a layer root, not just files below it.
  return source_layer(rel.as_posix() + "/")


QT_LAYERS = {"QtCore": 1, "QtGui": 2, "QtWidgets": 3, "QtSvg": 3}

MD_FENCE_RE = re.compile(r"^\s*(?:```|~~~)")
MD_INLINE_CODE_RE = re.compile(r"`[^`]*`")
MD_LINK_RE = re.compile(r"\[[^\]]+\]\(([^)\s]+)\)")


def check_markdown_links(path: Path, rel_posix: str, text: str):
  in_fence = False
  for lineno, line in enumerate(text.splitlines(), 1):
    if MD_FENCE_RE.match(line):
      in_fence = not in_fence
      continue
    if in_fence:
      continue
    cleaned = MD_INLINE_CODE_RE.sub("", line)
    for m in MD_LINK_RE.finditer(cleaned):
      target = m.group(1).strip()
      if not target or target.startswith(("#", "http://", "https://", "mailto:")):
        continue
      if target.lower().startswith("file:"):
        yield f"{rel_posix}:{lineno}: forbidden local file URI in markdown link ({target})"
        continue
      path_part = target.split("#", 1)[0]
      if not path_part:
        continue
      resolved = (path.parent / path_part).resolve()
      try:
        resolved.relative_to(ROOT.resolve())
      except ValueError:
        yield f"{rel_posix}:{lineno}: markdown link escapes repository root ({target})"
        continue
      if not resolved.exists():
        yield f"{rel_posix}:{lineno}: broken markdown link ({target})"


def check_target_graph(lines):
  seen = set()
  for line in lines:
    fields = line.split("|")
    if len(fields) != 5 or fields[0] not in LINKS or not fields[2]:
      yield f"invalid production target record: {line}"
      continue
    target, links, base, sources, includes = fields
    if target in seen:
      yield f"duplicate production target: {target}"
    seen.add(target)
    for link in filter(None, links.split(";")):
      if link not in LINKS[target]:
        yield f"{target}: disallowed target dependency {link}"
    for kind, entries in (("source", sources), ("include", includes)):
      for entry in sorted(set(entries.split(";")) - {""}):
        path = Path(base) / entry.replace("\\", "/")
        layer = project_layer(path)
        if kind == "source" and "tests" in entry.replace("\\", "/").split("/"):
          yield f"{target}: test source in production target: {entry}"
        elif layer is not None and layer > LAYERS[target]:
          yield f"{target}: reverse {kind} dependency {entry}"
        if any(QT_LAYERS.get(part, 0) > LAYERS[target] for part in path.parts):
          yield f"{target}: forbidden Qt {kind} dependency {entry}"
  if "local_router" not in seen:
    yield "missing local_router in target graph"


def check_root_cmake(text):
  """Quick literal check only. CMake's generated target graph resolves variables."""
  commands = re.compile(
      r"^\s*(?:add_library|add_executable|target_sources|target_include_directories)"
      r"\s*\(\s*([^\s)]+)([^)]*)\)", re.I | re.M)
  text = re.sub(r"#[^\n]*", "", text).replace("\\", "/")
  for match in commands.finditer(text):
    if match[1] in LINKS and re.search(r'[/\s";:]tests(?:[/\s";>]|$)', match[2]):
      line = text.count("\n", 0, match.start(1)) + 1
      yield f"CMakeLists.txt:{line}: production target {match[1]} references tests/"


def check_compiled_deps(lines, build_dir, expected, targets):
  """Match the current Ninja object graph against valid transitive dep records."""
  # Use the generated paths (including AUTOMOC, .obj and CMake's hashed
  # directories), not guessed names or a count derived from source files.
  objects = {}
  for entry in targets:
    path, sep, _ = entry.replace("\\", "/").rpartition(": ")
    match = re.search(r"(?:^|/)CMakeFiles/([^/]+)\.dir/.+\.(?:o|obj)$", path)
    if sep and match and match[1] in expected:
      objects[posixpath.normpath(path)] = match[1]
  for target in sorted(expected - set(objects.values())):
    yield f"{target}: no production objects in Ninja graph"
  active = None
  seen = set()
  checked = set()
  for line in lines:
    if not line.startswith("    "):
      active = None
      match = re.match(r"^(.+): #?deps .*\(VALID\)$", line)
      if match:
        obj = posixpath.normpath(match[1].replace("\\", "/"))
        active = objects.get(obj)
        if active:
          seen.add(obj)
      continue
    if not active or (active, line) in checked:
      continue
    checked.add((active, line))
    path = build_dir / line.strip().replace("\\", "/")
    layer = project_layer(path)
    if layer is not None and layer > LAYERS[active]:
      yield f"{active}: reverse compiled dependency {path}"
    for part in path.parts[:-1]:
      if QT_LAYERS.get(part, 0) > LAYERS[active]:
        yield f"{active}: forbidden Qt dependency {path}"
        break
  for obj in sorted(objects.keys() - seen):
    yield f"{obj}: missing or stale Ninja dependencies; build the target before checking"


def is_ignored(rel: Path) -> bool:
  parts = rel.parts[:-1]
  if parts and (parts[0].startswith("build") or parts[0].startswith("out")):
    return True
  for part in parts:
    if part in IGNORE_DIRS:
      return True
  name = rel.name
  return any(name.endswith(suf) for suf in IGNORE_FILE_SUFFIXES)


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--target-graph", type=Path)
  parser.add_argument("--ninja", type=Path)
  args = parser.parse_args()
  violations = []
  if args.target_graph:
    lines = args.target_graph.read_text(encoding="utf-8").splitlines()
    violations.extend(check_target_graph(lines))
    if args.ninja:
      build = args.target_graph.resolve().parent
      targets = {line.split("|")[0] for line in lines} & LINKS.keys()
      def ninja(*args_):
        return subprocess.check_output([str(args.ninja), "-t", *args_], cwd=build,
                                       encoding="utf-8", errors="replace").splitlines()
      violations.extend(check_compiled_deps(ninja("deps"), build, targets,
                                            ninja("targets", "all")))
  elif args.ninja:
    parser.error("--ninja requires --target-graph")
  scanned = 0

  for top in ("", *SCAN_DIRS):
    base = ROOT / top
    if not base.exists():
      continue
    paths = base.rglob("*") if top else base.iterdir()
    for path in sorted(paths):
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

      if rel_posix == "CMakeLists.txt":
        violations.extend(check_root_cmake(text))
      if path.suffix.lower() == ".md":
        violations.extend(check_markdown_links(path, rel_posix, text))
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
        if reverse_include(rel_posix, line):
          violations.append(f"{rel_posix}:{lineno}: reverse project include")
        if source_layer(rel_posix) == 0:
          if ROUTER_FORBIDDEN_INC.search(line):
            violations.append(
                f"{rel_posix}:{lineno}: L0 local_router must have zero Qt includes")
        elif rel_posix.startswith("modules/canvas_core/"):
          if CORE_FORBIDDEN_INC.search(line):
            violations.append(
                f"{rel_posix}:{lineno}: L1 canvas_core cannot include QtGui/QtWidgets")
        elif rel_posix.startswith("modules/canvas_render/"):
          if RENDER_FORBIDDEN_INC.search(line):
            violations.append(
                f"{rel_posix}:{lineno}: L2 canvas_render cannot include QtWidgets")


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

  # Phase-3 P0-12 zero-hook gate: all first-party production headers must
  # contain zero test-only StepSmoke*/*ForTest hooks (migrated to CanvasTestPeer).
  hook_re = re.compile(r"\b(?:StepSmoke\w*|\w+ForTest|\w+_for_test_?)\b")
  hook_baseline = 0
  hook_total = 0
  for hdir in ("include", "modules"):
    base = ROOT / hdir
    if not base.exists():
      continue
    for hp in sorted(base.rglob("*.h")):
      if not is_ignored(hp.relative_to(ROOT)):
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
