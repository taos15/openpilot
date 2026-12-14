# Releases

## Versioning

PachyPilot uses [Semantic Versioning](https://semver.org/) (`MAJOR.MINOR.PATCH`) for its own releases. This version number is separate from the upstream openpilot version. For example, the pinned baseline is upstream 0.11.3, as recorded in [RELEASES.md](https://github.com/taos15/pachypilot/blob/dev/RELEASES.md). Release notes say which upstream openpilot version each PachyPilot release is based on.

No PachyPilot version has been released yet.

## Promotion path

A change moves through the stages below in order. The artifact that gets promoted is the same one that was built and tested. Nothing is rebuilt between candidate and release.

1. **Pull request to `dev`** in `taos15/pachypilot`. Changes are reviewed and integrated here.
2. **`dev` to `main`.** `main` is advanced from `dev` when a set of changes is ready to package.
3. **Candidate.** A release-candidate tag on `main` identifies the source. The delivery workflow packages that revision, including both pinned dependency patches, and verifies the package builds. Once publishing is enabled, it delivers the candidate to `pachypilot-test` in `taos15/openpilot`. Installability and the [validation gates](validation.md) are separate from a successful package build.
4. **Promotion.** If the candidate passes, that same artifact is published to `pachypilot-release`. If it fails, the fix goes back through step 1.

These stages describe the intended process. Live publishing remains disabled until permissions for the two installer refs are verified. Neither installer channel is available to use yet.

## Repositories and remotes

| Remote name | Repository | Use |
|-------------|------------|-----|
| `origin` | [taos15/pachypilot](https://github.com/taos15/pachypilot) | PachyPilot source: `dev`, `main`, pull requests |
| `upstream` | [commaai/openpilot](https://github.com/commaai/openpilot) | Upstream openpilot, used to merge new upstream release source revisions |
| `installer` | [taos15/openpilot](https://github.com/taos15/openpilot) | Installable build branches (`pachypilot-test`, `pachypilot-release`) for `installer.comma.ai`. Also holds archived branches. |

To set up a local clone with the same remotes:

```bash
git clone git@github.com:taos15/pachypilot.git
cd pachypilot
git remote add upstream https://github.com/commaai/openpilot.git
git remote add installer git@github.com:taos15/openpilot.git
```

## Updating from upstream

The `dev` branch keeps upstream openpilot's history. The current baseline is upstream commit `825e2ae25`. To update, merge the source revision behind the chosen upstream release through a pull request to `dev`, not the prebuilt installer branch. Review both dependency patches against the new pins, then follow the promotion path above.
