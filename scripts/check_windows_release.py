#!/usr/bin/env python3
"""Run one Windows release-check configuration from a VS x64 developer shell."""

import argparse
import hashlib
import os
from pathlib import Path
import subprocess
import sys


# Qt Project's online installer packages. Digests from the corresponding
# .meta4 manifests; check before extraction, regardless of mirror redirects.
QT_REPOSITORY = ("https://download.qt.io/online/qtsdkrepository/windows_x86/"
                 "desktop/qt5_51211/qt.qt5.51211.win64_msvc2017_64/")
QT_SHA256 = {
    "qtbase": "14acf6cb8cf830adc2c99a517cb0bbef6969906619c36fad72cd2306838aedd9",
    "qtsvg": "27ae80454cc8dcac0a8bc21b932dbdf7233be13a58623bd04d8cc9a94cea79d5",
}
NATIVE_MARKERS = (
    b"BUILTIN_PROJECT_PASS preset=showcase",
    b"WINDOWS_FIDELITY_PASS qt=5.12.11 platform=windows build=Release fixture=synthetic",
)


def install_qt(directory):
    directory.mkdir()
    for module, digest in QT_SHA256.items():
        filename = f"5.12.11-0-202105210517{module}-Windows-Windows_10-MSVC2017-Windows-Windows_10-X86_64.7z"
        archive = directory / filename
        subprocess.run(["curl.exe", "--fail", "--location", "--retry", "3",
                        "--max-time", "180", "--output", archive, QT_REPOSITORY + filename],
                       check=True)
        if hashlib.sha256(archive.read_bytes()).hexdigest() != digest:
            raise RuntimeError(f"Wrong SHA-256 for {module}")
        subprocess.run(["7z.exe", "x", "-y", "-bd", f"-o{directory}", archive],
                       check=True, stdout=subprocess.DEVNULL)

    qt = directory / "5.12.11" / "msvc2017_64"
    (qt / "bin" / "qt.conf").write_text("[Paths]\nPrefix=..\n", encoding="ascii")
    return qt


def require_native(executable, selector, markers):
    result = subprocess.run([executable, selector],
                            env={**os.environ, "QT_QPA_PLATFORM": "windows"},
                            stdout=subprocess.PIPE, timeout=180)
    sys.stdout.buffer.write(result.stdout)
    result.check_returncode()
    lines = result.stdout.splitlines()
    for marker in markers:
        if lines.count(marker) != 1:
            raise RuntimeError(f"Missing or duplicate native marker: {marker!r}")


def check_native(executable):
    require_native(executable, "--windows-fidelity-only", NATIVE_MARKERS)


def check_native_save_recovery(executable):
    require_native(executable, "--windows-save-recovery-only",
                   (b"WINDOWS_SAVE_RECOVERY_PASS qt=5.12.11 platform=windows",))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", choices=["Debug", "Release"])
    parser.add_argument("--qt", type=Path, help="Use an existing Qt 5.12.11 msvc2017_64 prefix")
    args = parser.parse_args()
    if sys.platform != "win32":
        parser.error("Requires a native Windows host")
    os.chdir(Path(__file__).resolve().parents[1])
    head = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    if head != os.environ.get("GITHUB_SHA", head):
        raise RuntimeError("Checkout does not match the requested revision")
    print(f"Checking {head} ({args.config})")
    build = Path.cwd() / f"out-qt512-{args.config}"
    build.mkdir()  # Never reuse another build's binaries, cache or logs.
    qt = args.qt.resolve(strict=True) if args.qt else install_qt(build / "sdk")
    os.environ["PATH"] = str(qt / "bin") + os.pathsep + os.environ["PATH"]
    os.environ["QT_PLUGIN_PATH"] = str(qt / "plugins")
    os.environ["QT_QPA_PLATFORM_PLUGIN_PATH"] = str(qt / "plugins" / "platforms")
    version = subprocess.check_output([qt / "bin/qmake.exe", "-query", "QT_VERSION"],
                                      text=True).strip()
    print(f"Qt {version} ({qt})")
    if version != "5.12.11":
        raise RuntimeError("Expected Qt 5.12.11")
    subprocess.run(["clang++", "--version"], check=True)
    subprocess.run(["cmake", "-S", ".", "-B", build, "-G", "Ninja",
                    f"-DCMAKE_BUILD_TYPE={args.config}", f"-DCMAKE_PREFIX_PATH={qt}",
                    "-DCMAKE_CXX_COMPILER=clang++", "-DLOCALROUTE_WERROR=ON",
                    "-DLOCALROUTE_BUILD_TESTS=ON", "-DLOCALROUTE_BUILD_CANVAS_APP=ON"],
                   check=True)
    cache = (build / "CMakeCache.txt").read_text(encoding="utf-8").splitlines()
    for package in ("Qt5Core", "Qt5Gui", "Qt5Widgets", "Qt5Svg"):
        if f"{package}_DIR:PATH={qt.as_posix()}/lib/cmake/{package}" not in cache:
            raise RuntimeError(f"Unexpected {package} installation")
    subprocess.run(["cmake", "--build", build, "--parallel", "4"], check=True)
    subprocess.run([sys.executable, "scripts/check_canvas_tests.py", build], check=True)
    with (build / "tests.txt").open("wb") as listing:
        subprocess.run(["ctest", "-N"], cwd=build, stdout=listing, check=True)
    subprocess.run(["ctest", "--no-tests=error", "--timeout", "300",
                    "--output-on-failure"], cwd=build, check=True)
    executable = build / "test_canvas_ui.exe"
    check_native_save_recovery(executable)
    if args.config == "Release":
        check_native(executable)
    print(f"WINDOWS_CHECK_PASS commit={head} config={args.config}")


if __name__ == "__main__":
    main()
