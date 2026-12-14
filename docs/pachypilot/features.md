# Feature status

> [!IMPORTANT]
> Implementation is in progress on `dev`, and every feature on this page remains **pending hardware and vehicle validation**. The jvePilot steering torque tune and read-only UI changes are wired. Experimental stock-ACC control and independent lateral control are in review behind two separate default-off settings. This page does not provide enabling instructions before successful verification.

For each feature, this page separates two things:

* **jvePilot reference:** how the jvePilot fork historically did it. This is background only.
* **PachyPilot status:** the current implementation state, not a validation claim.

## Feature decisions

| Feature | PachyPilot decision | Current status |
|---------|---------------------|----------------|
| Hybrid ACC (automatic set speed) | Experimental | In review; covered by the dedicated default-off stock-ACC setting |
| Auto Follow | Experimental | In review; covered by the dedicated default-off stock-ACC setting |
| ACC Eco | Experimental | In review with automatic set-speed control |
| Slow in curves | Experimental | In review with automatic set-speed control |
| jvePilot steering torque tune | Implemented on `dev` | Wired; pending verification |
| Independent lateral control | Experimental | In review behind a separate default-off setting |
| ACC Ready on Start | **Dropped** | Not planned. PachyPilot does not activate factory ACC at startup; the driver turns it on manually. |
| Read-only HUD indicators | Implemented on `dev` | Wired in both UI layouts; display only and pending verification |
| Blind-spot lane highlight | Implemented on `dev` | Read-only display with a toggle; pending verification |

## Reference source

The feature set is modeled on [jvePilot](https://github.com/j-vanetten/openpilot) by John Van Etten, a Chrysler/Jeep openpilot fork. The reference snapshot is jvePilot commit `e72ca1ac` ("more braking"). jvePilot's git history is not imported into PachyPilot. See [Provenance and credits](provenance.md).

## Baseline: upstream openpilot on this car

PachyPilot's release target and hardware-validation target is the **2025 Chrysler Pacifica PHEV with factory Adaptive Cruise Control**. On the Pacifica Hybrid, upstream openpilot only steers. Throttle and brakes stay with the stock OEM ACC, and openpilot does not command acceleration. See the Pacifica Hybrid row in [CARS.md](../CARS.md) for the upstream minimum engage and steering speeds.

## Vehicle identification

PachyPilot uses opendbc's resolved platform instead of a separate model-year rule. Its Pacifica features key on the native `CHRYSLER_PACIFICA_2019_HYBRID` platform, which upstream currently lists as the Pacifica Hybrid 2019–25. Later model years that resolve to the same native platform are not excluded by year. This describes code eligibility only: it is not a claim that any year, including 2025, has been validated on hardware or in a vehicle.

Automatic detection is the default. A manual vehicle selection is also available, with these limits:

* It is applied only when fresh (not cached) exact firmware evidence matches the selected platform and native detection did not resolve the car on its own.
* It never overrides a conflicting native result. If native detection resolves a different platform, the native result stands. An unknown or empty selection falls back to automatic detection.
* An applied manual choice is recorded as a fixed fingerprint, not a firmware fingerprint. The experimental stock-ACC and independent lateral functions require a firmware fingerprint, so a manual choice cannot turn them on.

## Upstream safety constraint and experimental work

The Chrysler safety mode at the pinned upstream baseline (`opendbc/safety/modes/chrysler.h`, the `CRUISE_BUTTONS` check in the TX hook) lets openpilot send only two cruise-button messages:

* **cancel**, at any time
* **resume**, only while controls are allowed

It blocks every other cruise-button message. Steering is gated by the stock cruise state (`pcm_cruise_check`), so lateral control is only allowed while factory ACC is engaged.

The `dev` branch now contains experimental changes intended to support stock-ACC speed and gap control and independent lateral control. The stock-ACC functions share one dedicated default-off setting; independent lateral control has another. Their presence on `dev` does not make them supported or validated, and no enabling instructions are published before successful verification.

## Hybrid ACC

**jvePilot reference.** jvePilot let openpilot's longitudinal plan set the factory ACC speed by sending steering-wheel cruise-button messages. The driver set a maximum speed on the device, and the car's ACC kept control of gas and brakes. jvePilot's own notes list its limits: small speed reductions may only lift the throttle, ACC has a minimum set speed of about 20 mph, and ACC reacts poorly to vehicles that are already stopped.

**PachyPilot status.** An experimental implementation is in review behind the dedicated default-off stock-ACC setting. Stock OEM ACC retains throttle and brake control. The implementation has not been verified on hardware or in the target vehicle.

## Auto Follow

**jvePilot reference.** jvePilot changed the factory follow-distance setting based on vehicle speed: shorter gaps at low speed, longer gaps at high speed. The speed thresholds could be configured.

**PachyPilot status.** An experimental implementation is in review as part of the default-off stock-ACC work. It has not been verified on hardware or in the target vehicle.

## ACC Eco

**jvePilot reference.** jvePilot limited how far the ACC set speed could sit above the current speed, which softened acceleration. It had off, level 1, and level 2 settings, and the selection persisted between drives.

**PachyPilot status.** An experimental implementation is in review with automatic set-speed control under the default-off stock-ACC setting. Stock OEM ACC continues to control throttle and brakes.

## Slow in curves

**jvePilot reference.** jvePilot lowered the target speed in curves, with tunable speed-ratio and drop-off parameters, and applied it through its set-speed control.

**PachyPilot status.** An experimental implementation is in review with automatic set-speed control under the default-off stock-ACC setting. It has not been verified on hardware or in the target vehicle.

## jvePilot lateral steering and independent lateral control

**jvePilot reference.** jvePilot changed lateral control in two ways. It had its own steering tuning, and it had Always On Lateral Control (AOLC), which kept steering active while factory ACC was not engaged so the driver could handle gas and brakes.

**PachyPilot status.** The jvePilot steering torque tune is currently wired on `dev` without changing the stock ACC engagement or speed envelope. Independent lateral control is a separate experimental implementation in review behind its own default-off setting. Host demand cannot authorize steering by itself; authorization requires a deliberate physical switch action, and braking, cancellation, or a fault removes it. Neither change has completed hardware or vehicle validation.

## ACC Ready on Start (dropped)

**jvePilot reference.** jvePilot switched factory ACC to its ready state at vehicle start, so lateral control was available sooner.

**PachyPilot status.** Dropped. PachyPilot does not switch factory ACC on at startup or send any message to do so. The driver turns factory ACC on manually.

## Read-only HUD indicators and blind-spot highlighting

Read-only ACC ready/active and pedal indicators are wired on `dev`. Blind-spot lane highlighting is also wired and has a display toggle. These UI changes only display information: they send no messages to the car, do not engage or override anything in the vehicle, and are separate from the dropped ACC Ready on Start feature. Their behavior remains pending hardware and vehicle verification.

## UI layouts

Upstream openpilot ships two UIs:

* the full-size UI under `openpilot/selfdrive/ui/layouts`, used on comma 3X and other `tici`/`tizi` device types
* the compact `mici` UI under `openpilot/selfdrive/ui/mici`, used on comma four

`gui_app.big_ui()` in `openpilot/system/ui/lib/application.py` chooses between them. The read-only PachyPilot indicators are wired in **both** layouts.
