"""Side-effect-free source references for offline policy comparison.

Sources inspected directly:
* JVE January 65b85054245b4acb05ff933d266999439376ed18.
* JVE April e72ca1acff6feb3833925f32a91e73ceaeacd3f1.
* Upstream 825e2ae257c71c006870175b6ad510b2e501dfe2, whose CurveSpeed policy
  was introduced by 21f7747d3595c27f2eadc7c01608ecf9c327c1ad.

JVE hybrid references consume recorded planner trajectories; they do not
reconstruct the MPC, model parsing or parameter storage. JVE curve references
cover only the non-experimental ACC speed-cap branch, not turn acceleration
clipping or planner filter state. Upstream references cover CurveSpeed and its
addition to model acceleration, not accel boost or candidate arbitration.
Standard-library mean/floating arithmetic is an approximation of NumPy.

The JVE curve implementation is identical at the January and April revisions.
Its speed cap and upstream's acceleration offset are deliberately not merged:
the comparison flags simultaneous active curvature limiting so double policy
application can be investigated without inventing a cross-unit combined target.
All source constants and unit conversions are explicit scenario configuration.
"""

import math
from dataclasses import dataclass
from enum import Enum

from .policy import SetSpeedAction


@dataclass(frozen=True)
class JveFutureConfig:
  acceleration_extension_horizon_s: float
  max_future_accel_mps: float
  max_future_decel_mps: float
  planner_speed_bias_mps: float
  coast_decel_mps: float

  def __post_init__(self) -> None:
    values = tuple(vars(self).values())
    if not all(math.isfinite(value) and value >= 0 for value in values):
      raise ValueError("JVE future configuration must be finite and nonnegative")


@dataclass(frozen=True)
class JveEcoConfig:
  speed_ahead_mph: float
  reduction_rate: float
  reduction_start_speed_mps: float
  minimum_reduced_speed_ahead_mph: float
  mph_to_mps: float

  def __post_init__(self) -> None:
    if not all(math.isfinite(value) for value in vars(self).values()):
      raise ValueError("JVE Eco configuration must be finite")
    if self.speed_ahead_mph < 0 or self.minimum_reduced_speed_ahead_mph < 0 or self.mph_to_mps <= 0:
      raise ValueError("JVE Eco speeds must be nonnegative and mph_to_mps positive")


@dataclass(frozen=True)
class JveHybridConfig:
  future: JveFutureConfig
  decrease_hysteresis_mps: float
  display_round_to_unit: float
  display_unit_mps: float
  minimum_set_speed_mps: float
  eco: JveEcoConfig | None

  def __post_init__(self) -> None:
    values = (self.decrease_hysteresis_mps, self.display_round_to_unit, self.display_unit_mps, self.minimum_set_speed_mps)
    if not all(math.isfinite(value) and value >= 0 for value in values):
      raise ValueError("JVE hybrid configuration must be finite and nonnegative")
    if self.display_round_to_unit <= 0 or self.display_unit_mps <= 0:
      raise ValueError("JVE display units must be positive")


@dataclass(frozen=True)
class JveHybridSample:
  planner_speeds_mps: tuple[float, ...]
  planner_accels_mps2: tuple[float, ...]
  allow_throttle: bool
  vehicle_speed_mps: float
  driver_set_speed_mps: float
  current_set_speed_mps: float
  previous_target_mps: float


@dataclass(frozen=True)
class JveHybridReference:
  future_target_mps: float
  filtered_target_mps: float
  eco_limited_target_mps: float
  target_mps: float
  action: SetSpeedAction | None


def _mean(values: tuple[float, ...]) -> float:
  return math.fsum(values) / len(values)


def _clip(value: float, lower: float, upper: float) -> float:
  return min(max(value, lower), upper)


def jve_hybrid_reference(sample: JveHybridSample, config: JveHybridConfig) -> JveHybridReference:
  """Pure state transition of hybrid_acc_button and acc_hysteresis."""

  scalar_inputs = (sample.vehicle_speed_mps, sample.driver_set_speed_mps, sample.current_set_speed_mps, sample.previous_target_mps)
  trajectory_inputs = (*sample.planner_speeds_mps, *sample.planner_accels_mps2)
  if not all(math.isfinite(value) for value in (*scalar_inputs, *trajectory_inputs)):
    raise ValueError("JVE hybrid sample must be finite")
  if sample.planner_speeds_mps and not sample.planner_accels_mps2:
    raise ValueError("a nonempty JVE speed trajectory requires acceleration inputs")

  if sample.planner_speeds_mps:
    extension = _clip(
      _mean(sample.planner_accels_mps2) * config.future.acceleration_extension_horizon_s,
      -config.future.max_future_decel_mps,
      config.future.max_future_accel_mps,
    )
    future_target_mps = _mean(sample.planner_speeds_mps) + extension + config.future.planner_speed_bias_mps
  else:
    future_target_mps = 0.0
  if not sample.allow_throttle:
    future_target_mps = sample.vehicle_speed_mps - config.future.coast_decel_mps

  filtered_target_mps = sample.previous_target_mps
  if future_target_mps > filtered_target_mps:
    filtered_target_mps = future_target_mps
  elif future_target_mps < filtered_target_mps - config.decrease_hysteresis_mps:
    filtered_target_mps = future_target_mps

  target_mps = filtered_target_mps
  if config.eco is not None and config.eco.speed_ahead_mph:
    eco_limit_mph = config.eco.speed_ahead_mph
    diff = (sample.vehicle_speed_mps - config.eco.reduction_start_speed_mps) * config.eco.reduction_rate
    if 0 < diff < eco_limit_mph:
      eco_limit_mph = max(config.eco.minimum_reduced_speed_ahead_mph, eco_limit_mph - diff)
    target_mps = min(target_mps, sample.vehicle_speed_mps + eco_limit_mph * config.eco.mph_to_mps)
  eco_limited_target_mps = target_mps

  target_units = math.floor(min(sample.driver_set_speed_mps, target_mps) * config.display_round_to_unit)
  current_units = round(sample.current_set_speed_mps * config.display_round_to_unit)
  minimum_units = round(config.minimum_set_speed_mps * config.display_round_to_unit)
  if target_units < current_units and current_units > minimum_units:
    action = SetSpeedAction.DECREASE
  elif target_units > current_units:
    action = SetSpeedAction.INCREASE
  else:
    action = None
  return JveHybridReference(future_target_mps, filtered_target_mps, eco_limited_target_mps, target_units * config.display_unit_mps, action)


class JveCurveStatus(Enum):
  INACTIVE = "inactive"
  APPLIED = "applied"
  UNSUPPORTED_NEGATIVE_LATERAL_ACCEL = "unsupported_negative_lateral_accel"


@dataclass(frozen=True)
class JveCurveConfig:
  base_lateral_accel_mps2: float
  vehicle_speed_lateral_accel_slope: float
  speed_drop_off: float
  speed_ratio: float
  minimum_curvature_per_m: float

  def __post_init__(self) -> None:
    if not all(math.isfinite(value) for value in vars(self).values()):
      raise ValueError("JVE curve configuration must be finite")
    if self.minimum_curvature_per_m <= 0 or self.speed_ratio < 0:
      raise ValueError("JVE curve curvature must be positive and speed ratio nonnegative")


@dataclass(frozen=True)
class JveCurveSample:
  enabled: bool
  experimental_mode: bool
  vehicle_speed_mps: float
  desired_curvature_per_m: float


@dataclass(frozen=True)
class JveCurveReference:
  status: JveCurveStatus
  lateral_accel_limit_mps2: float | None
  speed_limit_mps: float | None


def jve_curve_reference(sample: JveCurveSample, config: JveCurveConfig) -> JveCurveReference:
  if not sample.enabled or sample.experimental_mode:
    return JveCurveReference(JveCurveStatus.INACTIVE, None, None)
  if not math.isfinite(sample.vehicle_speed_mps) or sample.vehicle_speed_mps < 0 or not math.isfinite(sample.desired_curvature_per_m):
    raise ValueError("JVE curve speed must be nonnegative and inputs finite")
  curvature_per_m = abs(sample.desired_curvature_per_m)
  if curvature_per_m == 0:
    return JveCurveReference(JveCurveStatus.INACTIVE, None, None)

  lateral_accel_mps2 = config.base_lateral_accel_mps2 - sample.vehicle_speed_mps * config.vehicle_speed_lateral_accel_slope
  if config.speed_drop_off != 2 and lateral_accel_mps2 > 0:
    lateral_accel_mps2 = math.sqrt(lateral_accel_mps2) ** config.speed_drop_off
  if lateral_accel_mps2 < 0:
    return JveCurveReference(JveCurveStatus.UNSUPPORTED_NEGATIVE_LATERAL_ACCEL, lateral_accel_mps2, None)
  speed_limit_mps = math.sqrt(lateral_accel_mps2 / max(curvature_per_m, config.minimum_curvature_per_m)) * config.speed_ratio
  return JveCurveReference(JveCurveStatus.APPLIED, lateral_accel_mps2, speed_limit_mps)


@dataclass(frozen=True)
class UpstreamCurveConfig:
  gravity_mps2: float
  max_lateral_accel_mps2: float
  max_accel_offset_mps2: float
  max_offset_jerk_mps3: float
  lookahead_time_s: float
  dt_s: float

  def __post_init__(self) -> None:
    if not all(math.isfinite(value) and value >= 0 for value in vars(self).values()):
      raise ValueError("upstream curve configuration must be finite and nonnegative")


@dataclass(frozen=True)
class UpstreamCurveSample:
  times_s: tuple[float, ...]
  velocities_mps: tuple[float, ...]
  yaw_rates_rad_s: tuple[float, ...]
  roll_rad: float
  previous_accel_offset_mps2: float
  model_accel_mps2: float


@dataclass(frozen=True)
class UpstreamCurveReference:
  target_offset_mps2: float
  accel_offset_mps2: float
  adjusted_model_accel_mps2: float
  threshold_triggered: bool


def upstream_curve_reference(sample: UpstreamCurveSample, config: UpstreamCurveConfig) -> UpstreamCurveReference:
  inputs = (*sample.times_s, *sample.velocities_mps, *sample.yaw_rates_rad_s, sample.roll_rad, sample.previous_accel_offset_mps2, sample.model_accel_mps2)
  if not all(math.isfinite(value) for value in inputs):
    raise ValueError("upstream curve sample must be finite")

  target_offset_mps2 = 0.0
  threshold_triggered = False
  for time_s, velocity_mps, yaw_rate_rad_s in zip(sample.times_s, sample.velocities_mps, sample.yaw_rates_rad_s, strict=False):
    lateral_accel_mps2 = velocity_mps * yaw_rate_rad_s - config.gravity_mps2 * sample.roll_rad
    if time_s < config.lookahead_time_s and abs(lateral_accel_mps2) >= config.max_lateral_accel_mps2:
      target_offset_mps2 = -config.max_accel_offset_mps2
      threshold_triggered = True
      break
  max_step_mps2 = config.max_offset_jerk_mps3 * config.dt_s
  accel_offset_mps2 = _clip(
    target_offset_mps2,
    sample.previous_accel_offset_mps2 - max_step_mps2,
    sample.previous_accel_offset_mps2 + max_step_mps2,
  )
  return UpstreamCurveReference(target_offset_mps2, accel_offset_mps2, sample.model_accel_mps2 + accel_offset_mps2, threshold_triggered)


@dataclass(frozen=True)
class CurvePolicyComparison:
  jve: JveCurveReference
  upstream: UpstreamCurveReference
  jve_speed_limit_active: bool | None
  upstream_offset_active: bool
  double_curvature_application: bool | None


def compare_curve_policies(
  nominal_speed_mps: float,
  jve_sample: JveCurveSample,
  jve_config: JveCurveConfig,
  upstream_sample: UpstreamCurveSample,
  upstream_config: UpstreamCurveConfig,
) -> CurvePolicyComparison:
  jve = jve_curve_reference(jve_sample, jve_config)
  upstream = upstream_curve_reference(upstream_sample, upstream_config)
  if jve.status == JveCurveStatus.UNSUPPORTED_NEGATIVE_LATERAL_ACCEL:
    jve_active = None
    double_application = None
  else:
    jve_active = jve.speed_limit_mps is not None and jve.speed_limit_mps < nominal_speed_mps
    double_application = jve_active and upstream.accel_offset_mps2 < 0
  return CurvePolicyComparison(jve, upstream, jve_active, upstream.accel_offset_mps2 < 0, double_application)
