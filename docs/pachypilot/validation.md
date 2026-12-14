# Hardware and validation

> [!WARNING]
> PachyPilot is a personal engineering build for controlled testing and potential upstream pull requests, not production software. It is **not validated for road use**. No PachyPilot build has run on a comma device or in the target car.

## Target vehicle

Exactly the **2025 Chrysler Pacifica Plug-in Hybrid (PHEV) with factory Adaptive Cruise Control**. Other Chrysler, Jeep, Dodge, or Ram vehicles are out of scope. Upstream openpilot's support for those vehicles is unchanged. Stock OEM ACC retains throttle and brake control, and PachyPilot does not activate ACC at startup.

## Devices

| Device | Role | Hardware status |
|--------|------|-----------------|
| comma 3X | Physical validation gate. Every build must pass on a comma 3X before it can be promoted. | Untested |
| comma four | Intended to work through upstream's comma four support and the `mici` UI | Untested on hardware |

PachyPilot uses the comma device's integrated Panda. No separate hardware Panda is part of the build.

## Planned validation gates

The first controlled drive comes after the software, installation, and parked checks below. It does not require a separate bench setup or a completed driving test. Passing the controlled drive is required for release promotion, not for starting that drive. See [Releases](releases.md).

1. **Software checks.** Run the upstream openpilot build and regression checks, and the upstream `opendbc` safety and MISRA checks. The full safety suite must pass with its existing 100% line and branch coverage gates. Add focused tests where the Pacifica changes introduce new behavior; do not skip upstream tests or lower the coverage thresholds.
2. **Install and boot.** The source package installs, boots, and rolls back on a comma 3X. Verify the full-size UI on the device and the comma four layout separately in headless tests; there is no physical comma four validation for the first release.
3. **Vehicle, parked.** Confirm the car's model year and powertrain independently of the platform fingerprint, which is shared across several model years. Verify vehicle recognition and that the internal Panda is running the expected firmware, and check for new faults. The source build produces a development-signed firmware pair. The inherited recovery path is designed to replace both the bootstub and app, but a successful host build does not demonstrate that this works on a 3X. Do not proceed if the firmware identity or boot path cannot be verified.
4. **Vehicle, controlled road testing.** Each feature is evaluated individually under controlled conditions, including the physical-switch demand and loss of lateral authority on braking, cancellation, or a fault for independent lateral control.

Local checks passed for the combined build, unit suite, upstream process replay, and the official opendbc safety and MISRA checks. The safety harness reported 4,104 tests per pass (410 skipped) and 100% line and branch coverage. No package has passed the device or parked checks. The experimental stock-ACC and independent lateral implementations remain behind separate default-off settings.

## What remains untested

Everything specific to PachyPilot on hardware or in the target vehicle:

* the wired jvePilot steering torque tune
* the read-only indicators in both UI layouts and the blind-spot lane-highlight toggle
* the experimental stock-ACC speed, gap, Eco, and curve behavior described in [Feature status](features.md)
* the 2025 Pacifica's native set-speed units, observed speed and gap increments, and priority of driver input over automation
* experimental independent lateral control and its authority-loss conditions
* installation and upgrade behavior
* comma four on hardware
* comma 3X on hardware

Upstream openpilot's own validation, described in [SAFETY.md](../SAFETY.md) and the main README, covers upstream code only and says nothing about PachyPilot changes.
