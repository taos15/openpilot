"""Apply PachyPilot's dependency patches without changing submodule commits."""

import argparse
import contextlib
import dataclasses
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
PATCH_DIRECTORY = Path("tools/pachypilot/patches")

EXIT_OK = 0
EXIT_ERROR = 1
EXIT_PIN_MISMATCH = 2
EXIT_UNEXPECTED_CHANGES = 3
EXIT_PATCH_ERROR = 4


@dataclasses.dataclass(frozen=True)
class Dependency:
  name: str
  pin: str
  patch: str

  @property
  def patch_path(self) -> Path:
    return PATCH_DIRECTORY / self.patch


DEPENDENCIES = (
  Dependency("opendbc_repo", "66b4002800e30b0ca28f91f73e7dd872da147c76", "opendbc_repo.patch"),
  Dependency("panda", "2ac5253ddb7f7533b7f082796cb7016ef71fdd1e", "panda.patch"),
)


class PatchError(Exception):
  def __init__(self, message: str, exit_status: int = EXIT_ERROR):
    super().__init__(message)
    self.exit_status = exit_status


def _git(repo: Path, *args: str, env: dict[str, str] | None = None,
         check: bool = True) -> subprocess.CompletedProcess[bytes]:
  command_env = None
  if env is not None:
    command_env = os.environ.copy()
    command_env.update(env)
  result = subprocess.run(
    ["git", "-C", str(repo), *args],
    capture_output=True,
    env=command_env,
    check=False,
  )
  if check and result.returncode != 0:
    detail = result.stderr.decode(errors="replace").strip()
    raise PatchError(f"git {' '.join(args)} failed in {repo}" + (f": {detail}" if detail else ""))
  return result


def _head(repo: Path) -> str:
  result = _git(repo, "rev-parse", "--verify", "HEAD^{commit}")
  return result.stdout.decode().strip()


def _untracked(repo: Path, index: Path | None = None) -> list[str]:
  env = {"GIT_INDEX_FILE": str(index)} if index is not None else None
  result = _git(repo, "ls-files", "--others", "--exclude-standard", "-z", env=env)
  return [os.fsdecode(path) for path in result.stdout.split(b"\0") if path]


def _index_is_head(repo: Path) -> bool:
  return _git(repo, "diff", "--cached", "--quiet", "--ignore-submodules=none", "HEAD", "--", check=False).returncode == 0


def _index_hides_worktree_changes(repo: Path) -> bool:
  # Lowercase status tags denote assume-unchanged/skip-worktree entries. An
  # alternate clean index catches their contents in the post-state check, but a
  # clean baseline must not use those flags to conceal a conflicting edit.
  assume_unchanged = _git(repo, "ls-files", "-v", "-z").stdout.split(b"\0")
  skip_worktree = _git(repo, "ls-files", "-f", "-z").stdout.split(b"\0")
  return (any(entry and chr(entry[0]).islower() for entry in assume_unchanged) or
          any(entry.startswith(b"S ") for entry in skip_worktree))


def _worktree_is_head(repo: Path) -> bool:
  return _git(repo, "diff", "--quiet", "--ignore-submodules=none", "HEAD", "--", check=False).returncode == 0


def _worktree_matches_index(repo: Path, index: Path) -> bool:
  env = {"GIT_INDEX_FILE": str(index)}
  return _git(repo, "diff", "--quiet", "--no-ext-diff", "--ignore-submodules=none", "--", env=env, check=False).returncode == 0


@contextlib.contextmanager
def _expected_index(repo: Path, patch: Path):
  with tempfile.TemporaryDirectory(prefix="pachypilot-patch-index-", dir="/tmp/opencode" if os.path.isdir("/tmp/opencode") else None) as temp_dir:
    index = Path(temp_dir) / "index"
    env = {"GIT_INDEX_FILE": str(index)}
    _git(repo, "read-tree", "HEAD", env=env)
    result = _git(repo, "apply", "--cached", "--binary", "--whitespace=nowarn", str(patch), env=env, check=False)
    if result.returncode != 0:
      detail = result.stderr.decode(errors="replace").strip()
      raise PatchError(f"patch cannot be applied to the pinned {repo.name} index" +
                       (f": {detail}" if detail else ""), EXIT_PATCH_ERROR)
    yield index


def _classify(root: Path, dependency: Dependency) -> str:
  repo = root / dependency.name
  patch = root / dependency.patch_path
  if not repo.is_dir():
    raise PatchError(f"dependency checkout is missing: {repo}; initialize submodules first", EXIT_PATCH_ERROR)
  if not patch.is_file() or patch.stat().st_size == 0:
    raise PatchError(f"dependency patch is missing or empty: {patch}", EXIT_PATCH_ERROR)

  actual_head = _head(repo)
  if actual_head != dependency.pin:
    raise PatchError(
      f"{dependency.name} is at {actual_head}, expected exact pin {dependency.pin}; " +
      "restore the pinned submodule before applying patches",
      EXIT_PIN_MISMATCH,
    )
  if not _index_is_head(repo):
    raise PatchError(f"{dependency.name} has staged changes; refusing to apply patches", EXIT_UNEXPECTED_CHANGES)
  if _index_hides_worktree_changes(repo):
    raise PatchError(f"{dependency.name} uses assume-unchanged or skip-worktree flags; refusing to apply patches",
                     EXIT_UNEXPECTED_CHANGES)

  # A temporary index gives an exact expected postimage, including untracked new
  # files. Merely accepting `git apply --reverse --check` would also accept
  # unrelated edits alongside the expected patch.
  with _expected_index(repo, patch) as index:
    if _worktree_matches_index(repo, index) and not _untracked(repo, index):
      return "applied"

  if _worktree_is_head(repo) and not _untracked(repo):
    return "clean"

  raise PatchError(
    f"{dependency.name} has unexpected or conflicting edits; only a clean pin or the exact patched post-state is accepted",
    EXIT_UNEXPECTED_CHANGES,
  )


def _verify_applied(root: Path, dependency: Dependency) -> None:
  if _classify(root, dependency) != "applied":
    raise PatchError(f"{dependency.name} did not reach the exact patched post-state", EXIT_PATCH_ERROR)


def _patch_paths(root: Path, dependency: Dependency) -> list[str]:
  repo = root / dependency.name
  patch = root / dependency.patch_path
  with _expected_index(repo, patch) as index:
    env = {"GIT_INDEX_FILE": str(index)}
    result = _git(repo, "diff", "--cached", "--name-only", "-z", "HEAD", "--", env=env)

  paths = []
  for raw_path in result.stdout.split(b"\0"):
    if not raw_path:
      continue
    relative = Path(os.fsdecode(raw_path))
    if relative.is_absolute() or ".." in relative.parts:
      raise PatchError(f"unsafe path in {dependency.patch}: {relative}", EXIT_PATCH_ERROR)
    paths.append((Path(dependency.name) / relative).as_posix())
  return paths


def _changed_files(root: Path, dependency: Dependency) -> list[str]:
  return [path for path in _patch_paths(root, dependency) if os.path.lexists(root / path)]


def _verify_copy(root: Path, copy_root: Path, dependencies: tuple[Dependency, ...]) -> None:
  for dependency in dependencies:
    for relative in _patch_paths(root, dependency):
      source = root / relative
      copied = copy_root / relative
      if not os.path.lexists(source):
        if os.path.lexists(copied):
          raise PatchError(f"stripped copy contains patched deletion: {relative}", EXIT_UNEXPECTED_CHANGES)
        continue
      if not os.path.lexists(copied):
        raise PatchError(f"stripped copy is missing patched file: {relative}", EXIT_UNEXPECTED_CHANGES)
      if source.is_symlink() or copied.is_symlink():
        if not source.is_symlink() or not copied.is_symlink() or os.readlink(source) != os.readlink(copied):
          raise PatchError(f"stripped copy has a symlink mismatch: {relative}", EXIT_UNEXPECTED_CHANGES)
        continue
      if not source.is_file() or not copied.is_file():
        raise PatchError(f"stripped copy has a file type mismatch: {relative}", EXIT_UNEXPECTED_CHANGES)
      if source.stat().st_mode != copied.stat().st_mode or source.read_bytes() != copied.read_bytes():
        raise PatchError(f"stripped copy has content or mode mismatch: {relative}", EXIT_UNEXPECTED_CHANGES)


def _record(root: Path, path: Path, dependencies: tuple[Dependency, ...], copy_verified: bool = False) -> None:
  records = []
  for dependency in dependencies:
    patch = root / dependency.patch_path
    records.append({
      "dependency": dependency.name,
      "pin": dependency.pin,
      "patch_sha256": hashlib.sha256(patch.read_bytes()).hexdigest(),
      "state": "exact-patch-post-state-verified",
    })
  output = {"schema_version": 1, "dependencies": records, "materialized_copy_verified": copy_verified}
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(json.dumps(output, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def main(argv: list[str] | None = None, *, root: Path = ROOT,
         dependencies: tuple[Dependency, ...] = DEPENDENCIES) -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--check", action="store_true", help="verify the exact patched post-state without modifying files")
  parser.add_argument("--record", type=Path, help="with --check, write a JSON post-state verification manifest")
  parser.add_argument("--verify-copy", type=Path, help=argparse.SUPPRESS)
  parser.add_argument("--list-files", action="store_true", help=argparse.SUPPRESS)
  args = parser.parse_args(argv)
  if args.record is not None and not args.check:
    parser.error("--record requires --check")
  if args.verify_copy is not None and not args.check:
    parser.error("--verify-copy requires --check")
  if args.list_files and (args.check or args.record is not None or args.verify_copy is not None):
    parser.error("--list-files cannot be combined with --check or --record")

  try:
    states = {dependency.name: _classify(root, dependency) for dependency in dependencies}
    if args.check or args.list_files:
      not_applied = [name for name, state in states.items() if state != "applied"]
      if not_applied:
        raise PatchError(
          f"dependency patches are not applied exactly: {', '.join(not_applied)}; " +
          "run: python3 tools/pachypilot/apply_dependency_patches.py",
          EXIT_UNEXPECTED_CHANGES,
        )
      if args.list_files:
        output = b"\0".join(
          os.fsencode(path)
          for dependency in dependencies
          for path in _changed_files(root, dependency)
        ) + b"\0"
        sys.stdout.buffer.write(output)
      if args.verify_copy is not None:
        _verify_copy(root, args.verify_copy, dependencies)
      if args.record is not None:
        _record(root, args.record, dependencies, copy_verified=args.verify_copy is not None)
      return EXIT_OK

    # Every dependency is classified before the first worktree is mutated.
    for dependency, state in zip(dependencies, states.values(), strict=True):
      if state == "applied":
        print(f"{dependency.name}: exact patch post-state already applied", file=sys.stderr)
        continue
      repo = root / dependency.name
      patch = root / dependency.patch_path
      result = _git(repo, "apply", "--binary", "--whitespace=nowarn", str(patch), check=False)
      if result.returncode != 0:
        detail = result.stderr.decode(errors="replace").strip()
        raise PatchError(f"failed to apply {dependency.patch}" + (f": {detail}" if detail else ""), EXIT_PATCH_ERROR)
      _verify_applied(root, dependency)
      print(f"{dependency.name}: applied {dependency.patch} at pinned {dependency.pin}", file=sys.stderr)
    return EXIT_OK
  except PatchError as error:
    print(f"apply_dependency_patches: {error}", file=sys.stderr)
    return error.exit_status


if __name__ == "__main__":
  raise SystemExit(main())
