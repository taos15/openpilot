import contextlib
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))
import apply_dependency_patches as patches

TEST_TMPDIR = "/tmp/opencode" if os.path.isdir("/tmp/opencode") else None


class DependencyPatchTest(unittest.TestCase):
  def setUp(self):
    self.temp_dir = tempfile.TemporaryDirectory(prefix="pachypilot-patch-test-", dir=TEST_TMPDIR)
    self.root = Path(self.temp_dir.name)
    (self.root / patches.PATCH_DIRECTORY).mkdir(parents=True)
    self.dependencies = tuple(
      patches.Dependency(name, self._make_dependency(name), f"{name}.patch")
      for name in ("opendbc_repo", "panda")
    )

  def tearDown(self):
    self.temp_dir.cleanup()

  def _git(self, repo: Path, *args: str, stdout=None):
    env = os.environ.copy()
    env.update({
      "GIT_CONFIG_GLOBAL": "/dev/null",
      "GIT_CONFIG_SYSTEM": "/dev/null",
      "GIT_TERMINAL_PROMPT": "0",
    })
    return subprocess.run(
      ["git", "-c", "core.hooksPath=/dev/null", "-c", "commit.gpgSign=false", "-C", str(repo), *args],
      env=env,
      check=True,
      stdout=stdout if stdout is not None else subprocess.PIPE,
      stderr=subprocess.PIPE,
    )

  def _make_dependency(self, name: str) -> str:
    repo = self.root / name
    repo.mkdir()
    self._git(repo, "init", "--quiet")
    self._git(repo, "config", "user.name", "Patch Test")
    self._git(repo, "config", "user.email", "patch-test@localhost")
    (repo / "existing.txt").write_text("base\n", encoding="utf-8")
    (repo / "removed.txt").write_text("remove me\n", encoding="utf-8")
    self._git(repo, "add", "existing.txt", "removed.txt")
    self._git(repo, "commit", "--quiet", "-m", "base")
    pin = self._git(repo, "rev-parse", "HEAD").stdout.decode().strip()

    (repo / "existing.txt").write_text("patched\n", encoding="utf-8")
    (repo / "existing.txt").chmod(0o755)
    (repo / "new file.txt").write_text(f"new {name}\n", encoding="utf-8")
    (repo / "removed.txt").unlink()
    self._git(repo, "add", "existing.txt", "new file.txt", "removed.txt")
    with (self.root / patches.PATCH_DIRECTORY / f"{name}.patch").open("wb") as stream:
      self._git(repo, "diff", "--cached", "--binary", "--full-index", "HEAD", stdout=stream)
    self._git(repo, "reset", "--hard", "--quiet", "HEAD")
    self._git(repo, "clean", "-fdq")
    return pin

  def _run(self, *args: str) -> int:
    stderr = io.StringIO()
    with contextlib.redirect_stderr(stderr):
      status = patches.main(list(args), root=self.root, dependencies=self.dependencies)
    self.last_stderr = stderr.getvalue()
    return status

  def test_apply_check_and_idempotent_already_applied(self):
    self.assertEqual(self._run("--check"), patches.EXIT_UNEXPECTED_CHANGES)
    self.assertIn("run: python3 tools/pachypilot/apply_dependency_patches.py", self.last_stderr)

    self.assertEqual(self._run(), patches.EXIT_OK)
    for dependency in self.dependencies:
      repo = self.root / dependency.name
      self.assertEqual((repo / "existing.txt").read_text(encoding="utf-8"), "patched\n")
      self.assertTrue((repo / "existing.txt").stat().st_mode & 0o111)
      self.assertEqual((repo / "new file.txt").read_text(encoding="utf-8"), f"new {dependency.name}\n")
      self.assertFalse((repo / "removed.txt").exists())
      self.assertEqual(self._git(repo, "rev-parse", "HEAD").stdout.decode().strip(), dependency.pin)
      self.assertEqual(self._git(repo, "diff", "--cached", "--quiet", "HEAD").returncode, 0)

    self.assertEqual(self._run(), patches.EXIT_OK)
    self.assertIn("already applied", self.last_stderr)
    self.assertEqual(self._run("--check"), patches.EXIT_OK)

  def test_list_files_contains_new_and_modified_files_not_deleted(self):
    self.assertEqual(self._run(), patches.EXIT_OK)
    binary_stdout = io.BytesIO()
    text_stdout = io.TextIOWrapper(binary_stdout, encoding="utf-8")
    with mock.patch("sys.stdout", text_stdout):
      self.assertEqual(self._run("--list-files"), patches.EXIT_OK)
      text_stdout.flush()
    files = {os.fsdecode(path) for path in binary_stdout.getvalue().split(b"\0") if path}
    self.assertEqual(files, {
      "opendbc_repo/existing.txt",
      "opendbc_repo/new file.txt",
      "panda/existing.txt",
      "panda/new file.txt",
    })

  def test_wrong_pin_fails_before_mutation(self):
    wrong = patches.Dependency(self.dependencies[1].name, "0" * 40, self.dependencies[1].patch)
    self.dependencies = (self.dependencies[0], wrong)
    self.assertEqual(self._run(), patches.EXIT_PIN_MISMATCH)
    self.assertEqual((self.root / "opendbc_repo/existing.txt").read_text(encoding="utf-8"), "base\n")
    self.assertFalse((self.root / "opendbc_repo/new file.txt").exists())

  def test_unexpected_edit_preflights_all_dependencies_before_mutation(self):
    conflicting = self.root / "panda/existing.txt"
    conflicting.write_text("local edit\n", encoding="utf-8")
    self.assertEqual(self._run(), patches.EXIT_UNEXPECTED_CHANGES)
    self.assertEqual(conflicting.read_text(encoding="utf-8"), "local edit\n")
    self.assertEqual((self.root / "opendbc_repo/existing.txt").read_text(encoding="utf-8"), "base\n")
    self.assertFalse((self.root / "opendbc_repo/new file.txt").exists())

  def test_extra_edit_or_file_rejected_in_already_applied_state(self):
    self.assertEqual(self._run(), patches.EXIT_OK)
    (self.root / "opendbc_repo/existing.txt").write_text("patched plus local edit\n", encoding="utf-8")
    self.assertEqual(self._run("--check"), patches.EXIT_UNEXPECTED_CHANGES)
    self.assertEqual(self._run(), patches.EXIT_UNEXPECTED_CHANGES)

    (self.root / "opendbc_repo/existing.txt").write_text("patched\n", encoding="utf-8")
    (self.root / "opendbc_repo/unrelated.txt").write_text("not in patch\n", encoding="utf-8")
    self.assertEqual(self._run("--check"), patches.EXIT_UNEXPECTED_CHANGES)

  def test_staged_change_is_rejected(self):
    repo = self.root / "panda"
    (repo / "existing.txt").write_text("staged local edit\n", encoding="utf-8")
    self._git(repo, "add", "existing.txt")
    self.assertEqual(self._run(), patches.EXIT_UNEXPECTED_CHANGES)
    self.assertEqual((self.root / "opendbc_repo/existing.txt").read_text(encoding="utf-8"), "base\n")

  def test_skip_worktree_cannot_hide_a_conflicting_edit(self):
    repo = self.root / "opendbc_repo"
    (repo / "existing.txt").write_text("hidden local edit\n", encoding="utf-8")
    self._git(repo, "update-index", "--skip-worktree", "existing.txt")
    self.assertEqual(self._run(), patches.EXIT_UNEXPECTED_CHANGES)
    self.assertIn("skip-worktree", self.last_stderr)
    self.assertEqual((repo / "existing.txt").read_text(encoding="utf-8"), "hidden local edit\n")
    self.assertEqual((self.root / "panda/existing.txt").read_text(encoding="utf-8"), "base\n")

  def test_missing_patch_fails_without_mutation(self):
    (self.root / self.dependencies[1].patch_path).unlink()
    self.assertEqual(self._run(), patches.EXIT_PATCH_ERROR)
    self.assertEqual((self.root / "opendbc_repo/existing.txt").read_text(encoding="utf-8"), "base\n")

  def test_check_records_verified_pins_and_patch_hashes(self):
    self.assertEqual(self._run(), patches.EXIT_OK)
    output = self.root / "verification.json"
    self.assertEqual(self._run("--check", "--record", str(output)), patches.EXIT_OK)
    record = json.loads(output.read_text(encoding="utf-8"))
    self.assertEqual(record["schema_version"], 1)
    self.assertFalse(record["materialized_copy_verified"])
    self.assertEqual([entry["dependency"] for entry in record["dependencies"]], ["opendbc_repo", "panda"])
    for entry, dependency in zip(record["dependencies"], self.dependencies, strict=True):
      self.assertEqual(entry["pin"], dependency.pin)
      self.assertEqual(entry["state"], "exact-patch-post-state-verified")
      self.assertEqual(len(entry["patch_sha256"]), 64)

  def test_stripped_copy_verifies_contents_modes_new_files_and_deletions(self):
    self.assertEqual(self._run(), patches.EXIT_OK)
    copy_root = self.root / "stripped"
    for dependency in self.dependencies:
      shutil.copytree(self.root / dependency.name, copy_root / dependency.name,
                      ignore=shutil.ignore_patterns(".git"))
    output = copy_root / "verification.json"
    self.assertEqual(self._run("--check", "--verify-copy", str(copy_root), "--record", str(output)), patches.EXIT_OK)
    self.assertTrue(json.loads(output.read_text(encoding="utf-8"))["materialized_copy_verified"])

    copied_existing = copy_root / "opendbc_repo/existing.txt"
    copied_existing.write_text("wrong copy\n", encoding="utf-8")
    self.assertEqual(self._run("--check", "--verify-copy", str(copy_root)), patches.EXIT_UNEXPECTED_CHANGES)
    copied_existing.write_text("patched\n", encoding="utf-8")
    copied_existing.chmod(0o644)
    self.assertEqual(self._run("--check", "--verify-copy", str(copy_root)), patches.EXIT_UNEXPECTED_CHANGES)
    copied_existing.chmod(0o755)

    copied_new = copy_root / "panda/new file.txt"
    copied_new.unlink()
    self.assertEqual(self._run("--check", "--verify-copy", str(copy_root)), patches.EXIT_UNEXPECTED_CHANGES)
    copied_new.write_text("new panda\n", encoding="utf-8")

    (copy_root / "panda/removed.txt").write_text("deleted file survived\n", encoding="utf-8")
    self.assertEqual(self._run("--check", "--verify-copy", str(copy_root)), patches.EXIT_UNEXPECTED_CHANGES)


if __name__ == "__main__":
  unittest.main()
