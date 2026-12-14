#!/usr/bin/env bash
set -euo pipefail

SOURCE_REPOSITORY="taos15/pachypilot"
TARGET_REPOSITORY="taos15/openpilot"
TARGET_URL="https://github.com/taos15/openpilot.git"
TEST_REF="refs/heads/pachypilot-test"
RELEASE_REF="refs/heads/pachypilot-release"
VALIDATION_TRAILER="PachyPilot-Package-Validation: manager-build-and-clean-tree-passed"

fail() {
  echo "pachypilot release: $*" >&2
  exit 1
}

source_dir() {
  local dir="${PACHYPILOT_SOURCE_DIR:-${GITHUB_WORKSPACE:-$PWD}}"
  git -C "$dir" rev-parse --show-toplevel >/dev/null 2>&1 || fail "source directory is not a git checkout: $dir"
  printf '%s\n' "$dir"
}

validate_tag() {
  local tag="${PACHYPILOT_SOURCE_TAG:-}"
  [[ "$tag" =~ ^v[0-9]+\.[0-9]+\.[0-9]+-rc\.[1-9][0-9]*$ ]] || \
    fail "source tag must match vX.Y.Z-rc.N (N starts at 1)"
  printf '%s\n' "$tag"
}

resolve_source() {
  local dir tag source_sha main_sha
  dir="$(source_dir)"
  tag="$(validate_tag)"
  main_sha="$(git -C "$dir" rev-parse --verify 'refs/remotes/origin/main^{commit}')" || \
    fail "origin/main is missing; fetch the full source repository"
  source_sha="$(git -C "$dir" rev-parse --verify "refs/tags/${tag}^{commit}")" || \
    fail "source tag does not resolve to a commit: $tag"
  [[ "$source_sha" =~ ^[0-9a-f]{40}$ ]] || fail "invalid source commit SHA"
  git -C "$dir" merge-base --is-ancestor "$source_sha" "$main_sha" || \
    fail "$tag ($source_sha) is not contained in origin/main"
  printf '%s\n' "$source_sha"
}

record_output() {
  local key="$1" value="$2"
  if [[ -n "${GITHUB_OUTPUT:-}" ]]; then
    printf '%s=%s\n' "$key" "$value" >> "$GITHUB_OUTPUT"
  fi
}

resolve_command() {
  local checkout="${1:-}" dir tag source_sha
  dir="$(source_dir)"
  tag="$(validate_tag)"
  source_sha="$(resolve_source)"
  if [[ "$checkout" == "--checkout" ]]; then
    git -C "$dir" checkout --detach "$source_sha"
    git -C "$dir" submodule sync --recursive
    git -C "$dir" submodule update --init --recursive
  elif [[ -n "$checkout" ]]; then
    fail "usage: resolve-source [--checkout]"
  fi
  record_output source_sha "$source_sha"
  echo "Verified $SOURCE_REPOSITORY $tag at $source_sha on origin/main"
}

check_source_clean() {
  local dir="$1" submodule_status
  python3 "$dir/tools/pachypilot/apply_dependency_patches.py" --check || \
    fail "source dependencies are not at the exact known patched post-state"
  git -C "$dir" diff --quiet --ignore-submodules=dirty || \
    fail "source working tree has tracked modifications; refusing to package an ambiguous identity"
  git -C "$dir" diff --cached --quiet --ignore-submodules=dirty || \
    fail "source index has staged modifications; refusing to package an ambiguous identity"
  if [[ -n "$(git -C "$dir" ls-files --others --exclude-standard)" ]]; then
    fail "source working tree has untracked non-submodule files; refusing to package an ambiguous identity"
  fi
  # The two patch-managed dependency worktrees were exactly verified above.
  # Every other initialized submodule must still be completely clean.
  # shellcheck disable=SC2016 # sm_path is provided by git submodule foreach.
  git -C "$dir" submodule foreach --quiet '
    case "$sm_path" in opendbc_repo|panda) exit 0 ;; esac
    if test -n "$(git status --porcelain --untracked-files=all --ignore-submodules=none)"; then
      echo "unexpected changes in $sm_path" >&2
      exit 1
    fi
  ' || fail "an unrelated source submodule has unexpected changes"
  submodule_status="$(git -C "$dir" submodule status --recursive)"
  if grep -q '^[+-U]' <<< "$submodule_status"; then
    echo "$submodule_status" >&2
    fail "source submodules do not match the tagged commit"
  fi
}

safe_work_dir() {
  local dir="$1" leaf="$2" base="${RUNNER_TEMP:-}"
  [[ -n "$base" ]] || fail "RUNNER_TEMP must be set"
  [[ "$dir" == "${base%/}/$leaf" ]] || fail "work directory must be exactly ${base%/}/$leaf"
}

require_trailer() {
  local dir="$1" trailer="$2" count
  count="$(git -C "$dir" show -s --format=%B HEAD | grep -Fxc -- "$trailer" || true)"
  [[ "$count" == "1" ]] || fail "candidate is missing unique identity trailer: $trailer"
}

verify_candidate() {
  local dir="$1" tag="$2" source_sha="$3" expected_sha="${4:-}" actual_sha status
  actual_sha="$(git -C "$dir" rev-parse --verify 'HEAD^{commit}')" || fail "candidate is not a commit"
  [[ "$actual_sha" =~ ^[0-9a-f]{40}$ ]] || fail "invalid candidate SHA"
  if [[ -n "$expected_sha" ]]; then
    [[ "$actual_sha" == "$expected_sha" ]] || fail "candidate SHA mismatch: expected $expected_sha, got $actual_sha"
  fi
  [[ -f "$dir/git_src_commit" ]] || fail "candidate has no git_src_commit"
  [[ -f "$dir/pachypilot_dependency_patches.json" ]] || fail "candidate has no dependency post-state verification manifest"
  [[ "$(cat "$dir/git_src_commit")" == "$source_sha" ]] || fail "candidate source identity does not match $tag"
  require_trailer "$dir" "PachyPilot-Source-Tag: $tag"
  require_trailer "$dir" "PachyPilot-Source-SHA: $source_sha"
  require_trailer "$dir" "$VALIDATION_TRAILER"
  [[ ! -e "$dir/prebuilt" ]] || fail "prebuilt candidates are outside this source-only release path"
  [[ ! -e "$dir/.gitmodules" ]] || fail "candidate unexpectedly contains submodules"
  status="$(git -C "$dir" status --porcelain)"
  [[ -z "$status" ]] || fail "candidate working tree is not clean"
  printf '%s\n' "$actual_sha"
}

build_command() {
  local dir candidate_dir tag source_sha expected_source candidate_sha message report uv_bin
  dir="$(source_dir)"
  candidate_dir="${PACHYPILOT_CANDIDATE_DIR:-}"
  safe_work_dir "$candidate_dir" pachypilot-candidate
  tag="$(validate_tag)"
  source_sha="$(resolve_source)"
  expected_source="$(git -C "$dir" rev-parse --verify 'HEAD^{commit}')"
  [[ "$expected_source" == "$source_sha" ]] || fail "checkout HEAD is not the verified source tag; run resolve-source --checkout"
  # A clean pinned source is an explicit supported packaging input. Apply all
  # dependency patches before check_source_clean verifies their exact post-state.
  python3 "$dir/tools/pachypilot/apply_dependency_patches.py"
  check_source_clean "$dir"

  # This is upstream's source packaging path. BRANCH is deliberately unset so
  # packaging itself cannot publish anything or build/sign firmware.
  env -u BRANCH -u INCLUDE_BIG_MODEL TARGET_DIR="$candidate_dir" \
    "$dir/tools/release/build_stripped.sh"

  # Fail closed unless the actual packaged tree builds and remains clean. Build
  # outputs are never committed or published; release firmware signing is not invoked.
  uv_bin="$(command -v uv || printf '%s/.local/bin/uv' "$HOME")"
  [[ -x "$uv_bin" ]] || fail "uv is missing; run source dependency setup before packaging"
  (
    cd "$candidate_dir"
    UV_PROJECT_ENVIRONMENT="$candidate_dir/.venv" "$uv_bin" sync --locked --all-extras
    export PATH="$candidate_dir/.venv/bin:$PATH" PYTHONPATH="$candidate_dir"
    env -u RELEASE -u CERT python3 openpilot/system/manager/build.py
    tools/release/check-dirty.sh
  )

  message="$(git -C "$candidate_dir" show -s --format=%B HEAD)"
  git -C "$candidate_dir" -c commit.gpgsign=false -c user.name='PachyPilot Release' -c user.email='pachypilot-release@users.noreply.github.com' \
    commit --amend -m "$message" \
      -m "PachyPilot-Source-Tag: $tag" \
      -m "PachyPilot-Source-SHA: $source_sha" \
      -m "$VALIDATION_TRAILER"

  candidate_sha="$(verify_candidate "$candidate_dir" "$tag" "$source_sha")"
  record_output candidate_sha "$candidate_sha"
  report="${RUNNER_TEMP%/}/pachypilot-candidate-report.json"
  write_report "$report" built "$tag" "$source_sha" "$candidate_sha" "$TEST_REF" not-approved
  echo "Built and validated source-only candidate $candidate_sha"
}

set_target_auth() {
  local token="${PACHYPILOT_TARGET_TOKEN:-}" encoded
  [[ -n "$token" ]] || fail "target publishing token is missing"
  encoded="$(printf 'x-access-token:%s' "$token" | base64 | tr -d '\n')"
  GIT_AUTH=(-c "http.https://github.com/.extraheader=AUTHORIZATION: basic $encoded")
}

remote_sha() {
  local ref="$1" authenticated="${2:-false}" allow_missing="${3:-false}" listing sha actual_ref extra
  local -a auth=()
  if [[ "$authenticated" == true ]]; then
    auth=("${GIT_AUTH[@]}")
  fi
  listing="$(git "${auth[@]}" ls-remote --refs "$TARGET_URL" "$ref")" || fail "cannot query $TARGET_REPOSITORY $ref"
  if [[ -z "$listing" ]]; then
    [[ "$allow_missing" == true ]] && return 0
    fail "remote ref does not exist: $ref"
  fi
  read -r sha actual_ref extra <<< "$listing"
  [[ "$sha" =~ ^[0-9a-f]{40}$ && "$actual_ref" == "$ref" && -z "${extra:-}" ]] || \
    fail "unexpected ls-remote response for $ref"
  printf '%s\n' "$sha"
}

push_exact() {
  local dir="$1" candidate_sha="$2" destination_ref="$3" actual_remote
  # Only these two fixed refs can reach this function. Hooks are disabled while
  # the cross-repository credential is present; source hooks are never executed.
  [[ "$destination_ref" == "$TEST_REF" || "$destination_ref" == "$RELEASE_REF" ]] || fail "refusing non-PachyPilot destination"
  # Contents-write tokens are repository-wide. Do not use one to publish until
  # the archive's other refs have verified server-side protection.
  local -r publishing_enabled=false
  [[ "$publishing_enabled" == true ]] || fail "live publishing disabled until installer ref restrictions are verified"
  set_target_auth
  actual_remote="$(remote_sha "$destination_ref" true true)"
  if [[ -n "$actual_remote" && "$actual_remote" == "$candidate_sha" ]]; then
    echo "$TARGET_REPOSITORY $destination_ref already contains $candidate_sha"
    return
  fi
  GIT_LFS_SKIP_PUSH=1 git -C "$dir" "${GIT_AUTH[@]}" -c core.hooksPath=/dev/null \
    push --force-with-lease="$destination_ref:$actual_remote" "$TARGET_URL" "$candidate_sha:$destination_ref"
  actual_remote="$(remote_sha "$destination_ref" true)"
  [[ "$actual_remote" == "$candidate_sha" ]] || fail "remote verification failed for $destination_ref"
}

publish_candidate_command() {
  local dir candidate_dir tag source_sha candidate_sha report
  dir="$(source_dir)"
  candidate_dir="${PACHYPILOT_CANDIDATE_DIR:-}"
  safe_work_dir "$candidate_dir" pachypilot-candidate
  tag="$(validate_tag)"
  source_sha="$(resolve_source)"
  candidate_sha="$(verify_candidate "$candidate_dir" "$tag" "$source_sha")"
  push_exact "$candidate_dir" "$candidate_sha" "$TEST_REF"
  report="${RUNNER_TEMP%/}/pachypilot-candidate-report.json"
  write_report "$report" published "$tag" "$source_sha" "$candidate_sha" "$TEST_REF" not-approved
  echo "Published source-only candidate $candidate_sha to $TARGET_REPOSITORY $TEST_REF"
}

validate_promotion_inputs() {
  local candidate_sha="${PACHYPILOT_CANDIDATE_SHA:-}" approval_sha="${PACHYPILOT_DEVICE_VALIDATION_SHA:-}"
  [[ "$candidate_sha" =~ ^[0-9a-f]{40}$ ]] || fail "candidate_sha must be a full lowercase 40-character commit SHA"
  [[ "$approval_sha" =~ ^[0-9a-f]{40}$ ]] || fail "device_validation_sha must be a full lowercase 40-character commit SHA"
  [[ "$approval_sha" == "$candidate_sha" ]] || \
    fail "device validation approval must name the exact candidate SHA being promoted"
}

prepare_promotion_command() {
  local dir promotion_dir tag source_sha candidate_sha observed_sha fetched_sha report
  dir="$(source_dir)"
  promotion_dir="${PACHYPILOT_PROMOTION_DIR:-}"
  safe_work_dir "$promotion_dir" pachypilot-promotion
  validate_promotion_inputs
  tag="$(validate_tag)"
  source_sha="$(resolve_source)"
  candidate_sha="$PACHYPILOT_CANDIDATE_SHA"

  observed_sha="$(remote_sha "$TEST_REF")"
  [[ "$observed_sha" == "$candidate_sha" ]] || \
    fail "pachypilot-test is $observed_sha, not requested candidate $candidate_sha"

  rm -rf -- "$promotion_dir"
  mkdir -p "$promotion_dir"
  git -C "$promotion_dir" init --quiet
  git -C "$promotion_dir" remote add origin "$TARGET_URL"
  git -C "$promotion_dir" fetch --depth=1 origin "$TEST_REF"
  fetched_sha="$(git -C "$promotion_dir" rev-parse --verify 'FETCH_HEAD^{commit}')"
  [[ "$fetched_sha" == "$candidate_sha" ]] || fail "fetched candidate SHA does not match the requested SHA"
  git -C "$promotion_dir" checkout --detach "$candidate_sha"
  verify_candidate "$promotion_dir" "$tag" "$source_sha" "$candidate_sha"
  record_output candidate_sha "$candidate_sha"
  report="${RUNNER_TEMP%/}/pachypilot-promotion-report.json"
  write_report "$report" validated "$tag" "$source_sha" "$candidate_sha" "$RELEASE_REF" approved-exact-sha
  echo "Validated exact device-approved candidate $candidate_sha; no ref has been modified"
}

publish_promotion_command() {
  local dir promotion_dir tag source_sha candidate_sha observed_sha report
  dir="$(source_dir)"
  promotion_dir="${PACHYPILOT_PROMOTION_DIR:-}"
  safe_work_dir "$promotion_dir" pachypilot-promotion
  validate_promotion_inputs
  tag="$(validate_tag)"
  source_sha="$(resolve_source)"
  candidate_sha="$PACHYPILOT_CANDIDATE_SHA"
  verify_candidate "$promotion_dir" "$tag" "$source_sha" "$candidate_sha"
  observed_sha="$(remote_sha "$TEST_REF")"
  [[ "$observed_sha" == "$candidate_sha" ]] || fail "candidate ref changed; refusing promotion"
  push_exact "$promotion_dir" "$candidate_sha" "$RELEASE_REF"
  report="${RUNNER_TEMP%/}/pachypilot-promotion-report.json"
  write_report "$report" promoted "$tag" "$source_sha" "$candidate_sha" "$RELEASE_REF" approved-exact-sha
  echo "Promoted exact source-only candidate $candidate_sha to $TARGET_REPOSITORY $RELEASE_REF"
}

write_report() {
  local path="$1" status="$2" tag="$3" source_sha="$4" candidate_sha="$5" destination_ref="$6" device_validation="$7"
  python3 - "$path" "$status" "$tag" "$source_sha" "$candidate_sha" "$destination_ref" "$device_validation" <<'PY'
import json
import sys

path, status, tag, source_sha, candidate_sha, destination_ref, device_validation = sys.argv[1:]
report = {
  "schema_version": 1,
  "status": status,
  "source_repository": "taos15/pachypilot",
  "source_tag": tag,
  "source_sha": source_sha,
  "candidate_sha": candidate_sha,
  "target_repository": "taos15/openpilot",
  "target_ref": destination_ref,
  "artifact_type": "upstream stripped source package",
  "package_validation": "python3 openpilot/system/manager/build.py and tools/release/check-dirty.sh passed before publication",
  "device_validation": device_validation,
  "installable_artifact": False,
  "limitations": "Branch-based source delivery only; a shallow source checkout can be used. No installer, OTA image, prebuilt release, or firmware artifact is published. Release firmware signing is not invoked, and this workflow does not perform on-device installation testing.",
}
with open(path, "w", encoding="utf-8") as stream:
  json.dump(report, stream, indent=2, sort_keys=True)
  stream.write("\n")
PY
}

case "${1:-}" in
  resolve-source)
    resolve_command "${2:-}"
    ;;
  build-candidate)
    build_command
    ;;
  publish-candidate)
    publish_candidate_command
    ;;
  prepare-promotion)
    prepare_promotion_command
    ;;
  publish-promotion)
    publish_promotion_command
    ;;
  *)
    fail "usage: $0 resolve-source [--checkout] | build-candidate | publish-candidate | prepare-promotion | publish-promotion"
    ;;
esac
