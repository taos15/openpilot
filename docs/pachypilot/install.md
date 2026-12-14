# Install and branches

> [!WARNING]
> There is **no tested PachyPilot binary and no published PachyPilot installation URL**. PachyPilot is a personal engineering build for controlled testing, not production software, and is not validated for road use. See [Hardware and validation](validation.md).

## Installation status

PachyPilot does not currently provide installation commands, custom-software URLs, or instructions for enabling experimental features. Those instructions will not be published until a build has successfully completed verification.

The intended release process remains a candidate build followed by validation and promotion of that same artifact. Publishing source code on a development branch does not create a tested or installable release. See [Releases](releases.md).

## Development branches

| Branch | Repository | Purpose |
|--------|------------|---------|
| `dev` | `taos15/pachypilot` | Integration branch. Pull requests target `dev`; current PachyPilot implementation work is in progress here. |
| `main` | `taos15/pachypilot` | Receives `dev` once a change is ready to be packaged as a candidate |

Do not install `dev` or `main` on a device. They are source branches, not installable builds.

## Upstream openpilot

To run stock openpilot, use the upstream instructions in the [PachyPilot README](https://github.com/taos15/pachypilot/blob/dev/README.md#upstream-openpilot) or at [comma.ai/setup](https://comma.ai/setup).
