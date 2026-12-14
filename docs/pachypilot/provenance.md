# Provenance and credits

## openpilot

PachyPilot is built on [openpilot](https://github.com/commaai/openpilot) by [comma.ai](https://comma.ai) and its contributors. The `dev` branch starts at upstream commit `825e2ae25` and keeps the original openpilot git history, so authorship of all upstream code can still be traced with `git log` and `git blame`.

openpilot is released under the MIT license. Some parts are released under other licenses, as stated in those parts. The upstream [LICENSE](https://github.com/taos15/pachypilot/blob/dev/LICENSE), copyright notices, indemnification terms, and the alpha-quality/no-warranty notice all still apply and have not been changed. Submodules (`panda`, `opendbc`, `msgq`, `rednose`, `teleoprtc`, `tinygrad`) keep their own licenses.

## jvePilot

The Chrysler-specific features (see [Feature status](features.md)) are modeled on [jvePilot](https://github.com/j-vanetten/openpilot) by John Van Etten. The reference is jvePilot commit `e72ca1ac`.

* jvePilot's git history is **not** imported. Because of that, git history will not credit ported code automatically. Any code ported from jvePilot should name jvePilot and the reference commit in its commit message and keep any attribution present in the source.
* jvePilot is an openpilot fork distributed under the same MIT `LICENSE` (Copyright (c) 2018, Comma.ai, Inc.). That notice is already present in PachyPilot.
* Feature names such as Auto Follow, ACC Eco, Always On Lateral Control, and ACC Ready on Start come from jvePilot. PachyPilot has dropped ACC Ready on Start.

## Dependency changes

PachyPilot keeps `opendbc` at `66b4002800e30b0ca28f91f73e7dd872da147c76` and Panda at `2ac5253ddb7f7533b7f082796cb7016ef71fdd1e`. The parent repository tracks its changes in `tools/pachypilot/patches/`, so a clean checkout does not depend on unpublished submodule commits. Source packaging materializes and verifies both patches before creating the installer tree. The same patched `opendbc` checkout supplies the Chrysler Python controller and the C safety code compiled into Panda.

For a development build, `tools/op.sh setup` materializes the patches after initializing submodules. For an already initialized checkout, run `python3 tools/pachypilot/apply_dependency_patches.py`; `--check` verifies the result without modifying the checkout. An unexpected pin or local edit is an error rather than a reason to overwrite files.

When updating upstream, review each patch against the new dependency pin, regenerate it from that exact revision, and repeat the software and device checks. A patch applying cleanly is not evidence that the relevant behavior is unchanged.

## Not affiliated

PachyPilot is an independent personal project. It is not affiliated with or endorsed by comma.ai, the jvePilot project, or Stellantis/Chrysler.
