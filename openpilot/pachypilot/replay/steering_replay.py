"""Offline, open-loop comparison of Pacifica's existing lateral controllers.

The same immutable synthetic or caller-supplied replay samples are passed to
fresh :class:`LatControlPID` and :class:`LatControlTorque` instances. Controller
outputs are observed only: they are never sent to a vehicle and never affect
later replay samples. This is not a vehicle dynamics simulation, recorded
vehicle evidence, a tuning validation, or a road-test readiness decision.

Both traces use steering-wheel degrees so ``lateral_reference`` can calculate
comparable metrics. PID supplies its desired angle directly. Torque supplies its
(delayed) desired lateral acceleration, which is converted to an angle with the
same ``VehicleModel`` and vehicle parameters used by the controllers. Current
angle, normalized output torque, saturation, and driver override are observed
from the common inputs and controller logs. Target definitions still differ
between the controllers, so metric deltas are descriptive rather than a claim
that either controller is better.

Replay is deliberately limited to active, positive-speed samples at ``DT_CTRL``
spacing. Inactive torque updates do not publish the desired lateral acceleration
needed for a common-unit target, so mixed active/inactive traces are rejected
rather than silently filtered or assigned invented targets. No file, parameter
storage, CAN, network, or runtime-control integration is performed.
"""

import math
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from itertools import pairwise
from typing import Any, SupportsFloat, SupportsIndex, cast

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from opendbc.car.car_helpers import interfaces
from opendbc.car.chrysler.values import CAR
from opendbc.car.structs import car
from opendbc.car.vehicle_model import VehicleModel

from .lateral_reference import (
  LateralComparison,
  LateralComparisonConfig,
  LateralSample,
  LateralTrace,
  compare_lateral_traces,
)


PACIFICA_PLATFORM = CAR.CHRYSLER_PACIFICA_2019_HYBRID


@dataclass(frozen=True)
class SteeringReplaySample:
  """One controller input; angles are degrees and curvature is inverse metres."""

  time_s: float
  active: bool
  speed_mps: float
  steering_angle_deg: float
  steering_rate_degps: float
  steering_pressed: bool
  roll_rad: float
  angle_offset_deg: float
  steer_limited_by_safety: bool
  desired_curvature_per_m: float
  curvature_limited: bool
  lateral_delay_s: float

  def __post_init__(self) -> None:
    numeric_values = (
      self.time_s,
      self.speed_mps,
      self.steering_angle_deg,
      self.steering_rate_degps,
      self.roll_rad,
      self.angle_offset_deg,
      self.desired_curvature_per_m,
      self.lateral_delay_s,
    )
    if not all(_is_finite(value) for value in numeric_values):
      raise ValueError("steering replay sample values must be finite numbers")
    if self.time_s < 0:
      raise ValueError("steering replay sample time must be nonnegative")
    if self.speed_mps <= 0:
      raise ValueError("steering replay speed must be positive")
    if self.lateral_delay_s < 0:
      raise ValueError("lateral delay must be nonnegative")
    flags = (self.active, self.steering_pressed, self.steer_limited_by_safety, self.curvature_limited)
    if not all(type(flag) is bool for flag in flags):
      raise ValueError("steering replay flags must be booleans")


@dataclass(frozen=True)
class SteeringReplayComparison:
  """Aligned traces and their descriptive metrics for one open-loop replay."""

  car_fingerprint: str
  pid_trace: LateralTrace
  torque_trace: LateralTrace
  metrics: LateralComparison


def _is_finite(value: object) -> bool:
  if isinstance(value, bool):
    return False
  try:
    return math.isfinite(cast(SupportsFloat | SupportsIndex, value))
  except TypeError:
    return False


def steering_samples_from_records(records: Iterable[Mapping[str, object]]) -> tuple[SteeringReplaySample, ...]:
  """Build inputs from simple mappings without performing any file I/O."""

  try:
    iterator = iter(records)
  except TypeError as exc:
    raise ValueError("steering replay records must be iterable") from exc
  samples = []
  for index, record in enumerate(iterator):
    if not isinstance(record, Mapping):
      raise ValueError(f"steering replay record {index} must be a mapping")
    try:
      sample = SteeringReplaySample(**cast(Any, record))
    except (TypeError, ValueError) as exc:
      raise ValueError(f"invalid steering replay record {index}: {exc}") from exc
    samples.append(sample)
  return tuple(samples)


def _validate_samples(samples: tuple[SteeringReplaySample, ...]) -> None:
  if len(samples) < 2:
    raise ValueError("steering replay requires at least two samples")
  if not all(isinstance(sample, SteeringReplaySample) for sample in samples):
    raise ValueError("steering replay inputs must be SteeringReplaySample values")
  if not all(sample.active for sample in samples):
    raise ValueError("steering comparison requires active samples so both controller targets are observable")
  for earlier, later in pairwise(samples):
    interval_s = later.time_s - earlier.time_s
    if interval_s <= 0:
      raise ValueError("steering replay sample times must be strictly increasing")
    if not math.isclose(interval_s, DT_CTRL, rel_tol=0.0, abs_tol=1e-9):
      raise ValueError(f"steering replay samples must be spaced at DT_CTRL ({DT_CTRL} s)")


def _update_controller(controller, sample: SteeringReplaySample, vehicle_model: VehicleModel):
  car_state = car.CarState.new_message()
  car_state.vEgo = sample.speed_mps
  car_state.steeringAngleDeg = sample.steering_angle_deg
  car_state.steeringRateDeg = sample.steering_rate_degps
  car_state.steeringPressed = sample.steering_pressed

  params = log.VehicleParameters.new_message()
  params.roll = sample.roll_rad
  params.angleOffsetDeg = sample.angle_offset_deg

  return controller.update(
    sample.active,
    car_state,
    vehicle_model,
    params,
    sample.steer_limited_by_safety,
    sample.desired_curvature_per_m,
    sample.curvature_limited,
    sample.lateral_delay_s,
  )


def _torque_target_angle_deg(
  desired_lateral_accel_mps2: float,
  sample: SteeringReplaySample,
  vehicle_model: VehicleModel,
) -> float:
  desired_curvature_per_m = desired_lateral_accel_mps2 / sample.speed_mps**2
  target_without_offset = math.degrees(vehicle_model.get_steer_from_curvature(-desired_curvature_per_m, sample.speed_mps, sample.roll_rad))
  return target_without_offset + sample.angle_offset_deg


def compare_pacifica_steering(
  samples: Iterable[SteeringReplaySample],
  config: LateralComparisonConfig,
  observed_at_s: float,
  replayed_at_s: float,
) -> SteeringReplayComparison:
  """Run fresh PID and torque controllers over identical Pacifica inputs.

  Pacifica's normal parameter setup selects the PID member of the lateral
  tuning union. A second, independently generated parameter instance is
  switched back to the existing torque configuration through the current car
  interface API; no tuning values are duplicated here.
  """

  try:
    replay_samples = tuple(samples)
  except TypeError as exc:
    raise ValueError("steering replay samples must be iterable") from exc
  _validate_samples(replay_samples)

  car_interface_class = interfaces[PACIFICA_PLATFORM]
  pid_cp = car_interface_class.get_non_essential_params(PACIFICA_PLATFORM)
  torque_cp = car_interface_class.get_non_essential_params(PACIFICA_PLATFORM)
  car_interface_class.configure_torque_tune(PACIFICA_PLATFORM, torque_cp.lateralTuning)

  pid_interface = car_interface_class(pid_cp)
  torque_interface = car_interface_class(torque_cp)
  vehicle_model = VehicleModel(pid_cp)
  pid_controller = LatControlPID(pid_cp.as_reader(), pid_interface, DT_CTRL)
  torque_controller = LatControlTorque(torque_cp.as_reader(), torque_interface, DT_CTRL)

  pid_samples = []
  torque_samples = []
  for sample in replay_samples:
    pid_output, pid_target_angle_deg, pid_log = _update_controller(pid_controller, sample, vehicle_model)
    torque_output, _, torque_log = _update_controller(torque_controller, sample, vehicle_model)
    torque_target_angle_deg = _torque_target_angle_deg(torque_log.desiredLateralAccel, sample, vehicle_model)

    common = {
      "time_s": sample.time_s,
      "current": sample.steering_angle_deg,
      "override": sample.steering_pressed,
    }
    pid_samples.append(
      LateralSample(
        **common,
        target=pid_target_angle_deg,
        observed_torque=pid_output,
        saturated=bool(pid_log.saturated),
      )
    )
    torque_samples.append(
      LateralSample(
        **common,
        target=torque_target_angle_deg,
        observed_torque=torque_output,
        saturated=bool(torque_log.saturated),
      )
    )

  pid_trace = LateralTrace("Pacifica PID", "deg", "normalized", observed_at_s, tuple(pid_samples))
  torque_trace = LateralTrace("Pacifica torque", "deg", "normalized", observed_at_s, tuple(torque_samples))
  metrics = compare_lateral_traces(pid_trace, torque_trace, config, replayed_at_s)
  return SteeringReplayComparison(str(PACIFICA_PLATFORM), pid_trace, torque_trace, metrics)
