#!/usr/bin/env python3
"""Format maintained C++ files only, excluding generated builds and dependencies."""

import argparse
from pathlib import Path
import shutil
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument("--check", action="store_true")
args = parser.parse_args()
formatter = shutil.which("clang-format")
if not formatter:
    parser.exit(2, "clang-format is required\n")

root = Path(__file__).resolve().parents[1]
files = sorted(
    str(path)
    for directory in ("main", "components", "simulation", "tests", "tools")
    for path in (root / directory).rglob("*")
    if path.suffix in (".cpp", ".hpp", ".h")
    and "dengfoc_v4" not in path.parts
)
flags = ["--dry-run", "--Werror"] if args.check else ["-i"]
subprocess.run([formatter, *flags, *files], check=True)
