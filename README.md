<div align="center" style="text-align: center;">

<h1>PachyPilot</h1>

<p>
  <b>A personal openpilot fork for the 2025 Chrysler Pacifica Plug-in Hybrid with factory ACC.</b>
</p>

<h3>
  <a href="docs/pachypilot/index.md">Docs</a>
  <span> · </span>
  <a href="docs/pachypilot/features.md">Feature status</a>
  <span> · </span>
  <a href="docs/pachypilot/validation.md">Validation</a>
  <span> · </span>
  <a href="https://github.com/commaai/openpilot">Upstream openpilot</a>
</h3>

</div>

> [!WARNING]
> **PachyPilot is a personal engineering build for controlled testing and development of potential upstream pull requests. It is not production software or validated for road use.** No PachyPilot build has run on a comma 3X, a comma four, or in a car. No tested binary or published installation URL is available.

## What PachyPilot is

PachyPilot builds on [openpilot](https://github.com/commaai/openpilot). Its release and hardware-validation target is the **2025 Chrysler Pacifica PHEV with factory Adaptive Cruise Control**. On this car, upstream openpilot steers and leaves throttle and brakes to the stock OEM ACC. The code keys on the native Pacifica Hybrid platform rather than on model year; that is not a validation claim for any year. See [Vehicle identification](docs/pachypilot/features.md#vehicle-identification).

PachyPilot's baseline is upstream openpilot commit `825e2ae25` (openpilot 0.11.3), and the `dev` branch keeps upstream's full history.

## Feature status

Implementation is in progress on `dev`; none of these changes has completed hardware or vehicle validation. The stock-ACC experiments share one dedicated default-off setting, and independent lateral control has a separate default-off setting. Enabling instructions will not be published before successful verification. See [Feature status](docs/pachypilot/features.md).

* **Hybrid ACC (automatic set speed), Auto Follow, ACC Eco, and slow in curves:** experimental implementations are in review. Stock OEM ACC retains throttle and brake control.
* **jvePilot steering torque tune:** currently wired, pending verification.
* **Independent lateral control:** experimental and in review. Lateral demand requires the physical switch, and braking, cancellation, or a fault removes lateral authority.
* **ACC Ready on Start:** dropped. PachyPilot does not activate factory ACC at startup; the driver turns it on manually.
* **Read-only UI indicators:** wired in **both UI layouts**, the comma 3X layout and the comma four (`mici`) layout. A read-only blind-spot lane-highlight toggle is also wired. These displays send nothing to the car.

These features are modeled on [jvePilot](https://github.com/j-vanetten/openpilot) by John Van Etten. jvePilot's history is not imported. See [Provenance and credits](docs/pachypilot/provenance.md).

## Hardware status

| Device | Status |
|--------|--------|
| comma 3X | Physical validation gate. Untested. |
| comma four | Untested on hardware |

PachyPilot uses the comma device's integrated Panda; no separate hardware Panda is part of the build.

## Install

There is **no tested PachyPilot binary and no published PachyPilot installation URL**. Installation and experimental-feature enabling instructions are intentionally not provided before successful verification.

See [Install and branches](docs/pachypilot/install.md).

## Development and releases

* PachyPilot uses Semantic Versioning, separate from openpilot's version numbers.
* Changes go through a pull request to `dev`, then `dev` is merged to `main`, then a candidate build is published to `pachypilot-test`. That same artifact is promoted to `pachypilot-release` only after it passes validation.
* Remotes: `origin` is [taos15/pachypilot](https://github.com/taos15/pachypilot), `upstream` is [commaai/openpilot](https://github.com/commaai/openpilot), and `installer` is [taos15/openpilot](https://github.com/taos15/openpilot), which holds installer branches and archives.

See [Releases](docs/pachypilot/releases.md).

## Upstream openpilot

PachyPilot is built on openpilot by [comma](https://comma.ai/). The upstream openpilot README content below is kept for reference and still applies to the upstream code in this repository, including the license, warranty disclaimer, and data-collection notes. The links and branch tables in it refer to **upstream openpilot**, not PachyPilot.

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

### Using openpilot in a car

To use openpilot in a car, you need four things:
1. **Supported Device:** a comma four, available at [comma.ai/shop/comma-four](https://comma.ai/shop/comma-four).
2. **Software:** The setup procedure for the comma four allows users to enter a URL for custom software. Use the URL `openpilot.comma.ai` to install the release version.
3. **Supported Car:** Ensure that you have one of [the 325+ supported cars](docs/CARS.md).
4. **Car Harness:** You will also need a [car harness](https://comma.ai/shop/car-harness) to connect your comma four to your car.

We have detailed instructions for [how to install the harness and device in a car](https://comma.ai/setup). Note that it's possible to run openpilot on [other hardware](https://blog.comma.ai/self-driving-car-for-free/), although it's not plug-and-play.


#### Branches

Running `master` and other branches directly is supported, but it's recommended to run one of the following prebuilt branches:

| comma four branch      | comma 3X branch        | URL                                    | description                                                                         |
|------------------------|------------------------|----------------------------------------|-------------------------------------------------------------------------------------|
| `release-mici`         | `release-tizi`         | openpilot.comma.ai                     | This is openpilot's release branch.                                                 |
| `release-mici-staging` | `release-tizi-staging` | openpilot-test.comma.ai                | This is the staging branch for releases. Use it to get new releases slightly early. |
| `nightly`              | `nightly`              | openpilot-nightly.comma.ai             | This is the bleeding edge development branch. Do not expect this to be stable.      |
| `nightly-dev`          | `nightly-dev`          | installer.comma.ai/commaai/nightly-dev | Same as nightly, but includes experimental development features for some cars.      |

For [chestnut](https://comma.ai/shop/chestnut), use the following installer URLs:

| branch                       | URL                                                        | description                                                                         |
|------------------------------|------------------------------------------------------------|-------------------------------------------------------------------------------------|
| `nightly-chestnut`           | installer.comma.ai/commaai/nightly-chestnut                | This is the bleeding edge development branch. Do not expect this to be stable.      |
| `nightly-chestnut-dev`       | installer.comma.ai/commaai/nightly-chestnut-dev            | Same as nightly, but includes experimental development features for some cars.      |

### To start developing openpilot

openpilot is developed by [comma](https://comma.ai/) and by users like you. We welcome both pull requests and issues on [GitHub](https://github.com/commaai/openpilot).

* Join the [community Discord](https://discord.comma.ai)
* Check out [the contributing docs](docs/CONTRIBUTING.md)
* Check out the [openpilot tools](tools/)
* Code documentation lives at [docs.comma.ai](https://docs.comma.ai)
* Information about running openpilot lives on the [community wiki](https://github.com/commaai/openpilot/wiki)

Want to get paid to work on openpilot? [comma is hiring](https://comma.ai/jobs#open-positions) and offers lots of [bounties](https://comma.ai/bounties) for external contributors.

### Safety and Testing

* openpilot observes [ISO26262](https://en.wikipedia.org/wiki/ISO_26262) guidelines, see [SAFETY.md](docs/SAFETY.md) for more details.
* openpilot has software-in-the-loop [tests](.github/workflows/tests.yaml) that run on every commit.
* The code enforcing the safety model is written in C, see [opendbc](https://github.com/commaai/opendbc#code-rigor) and [panda](https://github.com/commaai/panda#code-rigor) code rigor for more details.
* opendbc has software-in-the-loop [safety tests](https://github.com/commaai/opendbc/tree/master/opendbc/safety/tests) for every supported car.
* Internally, we have a hardware-in-the-loop [test suite](alfred.toml) that builds and tests openpilot on device.
* panda has additional hardware-in-the-loop [tests](https://github.com/commaai/panda/tree/master/tests/hitl).
* We run the latest openpilot in a testing closet containing 10 comma devices continuously replaying routes.

<details>
<summary>MIT Licensed</summary>

openpilot is released under the MIT license. Some parts of the software are released under other licenses as specified.

Any user of this software shall indemnify and hold harmless Comma.ai, Inc. and its directors, officers, employees, agents, stockholders, affiliates, subcontractors and customers from and against all allegations, claims, actions, suits, demands, damages, liabilities, obligations, losses, settlements, judgments, costs and expenses (including without limitation attorneys’ fees and costs) which arise out of, relate to or result from any use of this software by user.

**THIS IS ALPHA QUALITY SOFTWARE FOR RESEARCH PURPOSES ONLY. THIS IS NOT A PRODUCT.
YOU ARE RESPONSIBLE FOR COMPLYING WITH LOCAL LAWS AND REGULATIONS.
NO WARRANTY EXPRESSED OR IMPLIED.**
</details>

<details>
<summary>User Data and comma Account</summary>

By default, openpilot uploads driving data to our servers. You can also access your data through [comma connect](https://connect.comma.ai/). We use your data to train better models and improve openpilot for everyone.

openpilot is open source software, and users can disable data collection if they wish.

openpilot logs the road-facing cameras, CAN, GPS, IMU, magnetometer, thermal sensors, crashes, and operating system logs.
The driver-facing camera and microphone are only logged if you explicitly opt-in in settings.

By using openpilot, you agree to [our Privacy Policy](https://comma.ai/privacy). You understand that use of this software or its related services will generate certain types of user data, which may be logged and stored at the sole discretion of comma. By accepting this agreement, you grant an irrevocable, perpetual, worldwide right to comma for the use of this data.
</details>
