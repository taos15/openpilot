#!/usr/bin/env python3
import os
import re
import subprocess
import sys

HERE = os.path.abspath(os.path.dirname(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "../.."))

blacklist = [
  ".git/",
  ".venv/",
  ".github/workflows/",

  "matlab.*.md",

  # release scripts configure LFS for the big driving model and warps
  ".lfsconfig",
  ".gitattributes",
  ".git$",
  ".gitmodules",
  "tools/pachypilot/patches/",
]

# gets you through the blacklist
whitelist: list[str] = [r"^\.lfsconfig$"] if os.getenv("INCLUDE_BIG_MODEL") else []

if __name__ == "__main__":
  tracked_files = subprocess.check_output(["git", "ls-files", "-z", "--recurse-submodules"], cwd=ROOT).split(b"\0")
  # Patched dependency additions are intentionally untracked in the source
  # submodule checkouts. The patch helper verifies both exact post-states and
  # returns only patch-owned paths, never arbitrary untracked source files.
  patched_files = []
  if os.path.exists(os.path.join(ROOT, ".gitmodules")):
    patched_files = subprocess.check_output([
      sys.executable, os.path.join(ROOT, "tools/pachypilot/apply_dependency_patches.py"), "--list-files",
    ], cwd=ROOT).split(b"\0")
  emitted = set()
  for tracked_file in tracked_files + patched_files:
    if not tracked_file or tracked_file in emitted:
      continue
    emitted.add(tracked_file)

    rf = os.fsdecode(tracked_file)
    # Deleted patch paths remain in the source submodule index. Do not pass
    # nonexistent paths to cp in the stripped packaging step.
    if not os.path.lexists(os.path.join(ROOT, rf)):
      continue
    if not os.getenv("INCLUDE_BIG_MODEL") and rf.startswith("openpilot/selfdrive/modeld/models/big_"):
      continue
    blacklisted = any(re.search(p, rf) for p in blacklist)
    whitelisted = any(re.search(p, rf) for p in whitelist)
    if blacklisted and not whitelisted:
      continue

    sys.stdout.buffer.write(tracked_file + b"\0")
