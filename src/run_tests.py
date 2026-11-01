#!/usr/bin/env python3
"""Run the whole project test suite with one command (for people and for CI).

    python3 src/run_tests.py            # from the repository root
    cd src && python3 run_tests.py      # or from src/
    python3 src/run_tests.py -v         # print the output of every file
    python3 src/run_tests.py -k gestures # only files whose name contains "gestures"

Each file is run as a separate process the same way as manually:
    cd src && PYTHONPATH=. python3 <file>
Only Python 3.10+ and numpy are needed. mediapipe, OpenCV, matplotlib, pyserial are not required.
Exit code 0 — all files passed; 1 — at least one failed (the list is printed at the end).
"""
from __future__ import annotations

import argparse
import glob
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.abspath(__file__))  # the src/ directory

# What counts as a test (relative to src/). The order is the run order.
PATTERNS = [
    "main.py",
    "test_*.py",
    "system_integration_test.py",
    "tests/*.py",
    "simulation/test_*.py",
]
EXCLUDE = {"__init__.py", "run_tests.py"}


def discover() -> list[str]:
    seen: list[str] = []
    for pat in PATTERNS:
        for path in sorted(glob.glob(os.path.join(ROOT, pat))):
            rel = os.path.relpath(path, ROOT)
            if os.path.basename(rel) in EXCLUDE or rel in seen:
                continue
            seen.append(rel)
    return seen


def run_one(rel: str, verbose: bool, timeout: float) -> tuple[bool, str, float]:
    env = dict(os.environ)
    env["PYTHONPATH"] = ROOT + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    env.setdefault("PYTHONIOENCODING", "utf-8")
    env.setdefault("LANG", "C.UTF-8")
    t0 = time.monotonic()
    try:
        proc = subprocess.run(
            [sys.executable, rel],
            cwd=ROOT, env=env, timeout=timeout,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace",
        )
        ok, out = proc.returncode == 0, proc.stdout
    except subprocess.TimeoutExpired as e:
        ok, out = False, (e.stdout or "") + f"\n[run_tests] timeout after {timeout:.0f}s"
        if isinstance(out, bytes):
            out = out.decode("utf-8", "replace")
    dt = time.monotonic() - t0
    if verbose and out:
        print(out, end="" if out.endswith("\n") else "\n")
    return ok, out, dt


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-v", "--verbose", action="store_true", help="print the output of every file")
    ap.add_argument("-k", metavar="SUBSTR", help="run only files whose path contains SUBSTR")
    ap.add_argument("--timeout", type=float, default=600.0, help="limit per file, s (default 600)")
    ap.add_argument("--list", action="store_true", help="only show the list of files")
    args = ap.parse_args(argv)

    files = discover()
    if args.k:
        files = [f for f in files if args.k in f]
    if args.list:
        print("\n".join(files))
        return 0
    if not files:
        print("run_tests: no test files found", file=sys.stderr)
        return 1

    failed: list[tuple[str, str]] = []
    width = max(len(f) for f in files)
    print(f"run_tests: {len(files)} files, python {sys.version.split()[0]}, cwd={ROOT}", flush=True)
    for rel in files:
        ok, out, dt = run_one(rel, args.verbose, args.timeout)
        print(f"{'PASS' if ok else 'FAIL'}  {rel.ljust(width)}  {dt:6.1f}s", flush=True)
        if not ok:
            failed.append((rel, out))

    print()
    if failed:
        for rel, out in failed:
            tail = "\n".join(out.rstrip().splitlines()[-40:])
            print(f"----- FAILED: {rel} (last lines of output) -----\n{tail}\n")
        print(f"run_tests: FAILED {len(failed)}/{len(files)}: " + ", ".join(r for r, _ in failed))
        return 1
    print(f"run_tests: OK {len(files)}/{len(files)} files passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
