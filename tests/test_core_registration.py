"""Fail if CTest's local.* inventory diverges from the compiled test runner."""

from collections import Counter
import json
import subprocess
import sys


def main(runner, ctest, config):
    cases = subprocess.check_output([runner, "--list"], text=True).splitlines()
    command = [ctest, "--show-only=json-v1"]
    if config:
        command.extend(["-C", config])
    tests = json.loads(subprocess.check_output(command, text=True))["tests"]
    prefix = "local."
    registered = [test["name"][len(prefix):]
                  for test in tests if test["name"].startswith(prefix)]
    expected = Counter(cases)
    actual = Counter(registered)
    duplicates = sorted(case for case, count in expected.items() if count != 1)
    if not expected or duplicates or expected != actual:
        print("Expected a nonempty, unique, matching inventory of core tests.")
        print(f"Duplicate runner entries: {duplicates}")
        print(f"Missing from CTest: {sorted((expected - actual).elements())}")
        print(f"Unexpected in CTest: {sorted((actual - expected).elements())}")
        return 1
    print(f"All {len(cases)} core tests are registered.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(*sys.argv[1:]))
