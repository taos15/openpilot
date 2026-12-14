# PachyPilot

PachyPilot is a personal fork of [openpilot](https://github.com/commaai/openpilot) aimed at a single vehicle: the **2025 Chrysler Pacifica Plug-in Hybrid (PHEV) with factory Adaptive Cruise Control (ACC)**.

> [!WARNING]
> PachyPilot has not been tested on hardware and is **not validated for road use**. Nothing in these pages claims that a feature works in a car. Planned features are described as plans, not as delivered behavior.

## Baseline

PachyPilot's baseline is upstream openpilot commit `825e2ae25` ("release: set 0.11.3 release date"), and the `dev` branch keeps upstream's full git history. PachyPilot changes are built on top of that baseline. Check the [planned features](features.md) for what is still pending.

What upstream already provides for this car is documented in [CARS.md](../CARS.md). Upstream lists the "Chrysler Pacifica Hybrid 2019-25" with Adaptive Cruise Control (ACC), stock longitudinal control, and lateral control. On that platform openpilot steers, and the car's factory ACC keeps control of gas and brakes.

## Pages

| Page | Contents |
|------|----------|
| [Planned features](features.md) | Requested and blocked features, jvePilot lateral steering, the dropped ACC Ready on Start, the read-only HUD readiness indicator, and the two UI layouts |
| [Hardware and validation](validation.md) | Supported devices, the validation gates, and what remains untested |
| [Install and branches](install.md) | Expected installer URLs and what each branch is for |
| [Releases](releases.md) | Versioning, the promotion path from `dev` to release, and repository remotes |
| [Provenance and credits](provenance.md) | Where the code comes from, licensing, and attribution |
| [Upstream docs audit](docs-audit.md) | How the inherited openpilot docs apply to PachyPilot |
