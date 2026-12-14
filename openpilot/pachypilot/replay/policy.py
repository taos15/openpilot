"""Offline replay model of JVE set-speed and Auto Follow decisions.

Evidence is limited to static inspection of JVE commit e72ca1ac, especially
``hybrid_acc_button``, ``acc_hysteresis`` and ``auto_follow_button``. This model
uses an already-computed nominal planner speed: it does not reconstruct planner
acceleration extension, coasting, eco limits, pedal semantics or button timing.
No recorded-drive validation is implied. Returned values are comparison
advisories only, never vehicle commands, and ``None`` means no comparable
advisory is available.

All speeds are m/s and all times/ages are seconds. Speed-band thresholds,
rounding, hysteresis and freshness limits must be supplied by the replay
scenario; this module supplies no vehicle tuning values.
"""

import math
from bisect import bisect_right
from dataclasses import dataclass
from enum import Enum
from itertools import pairwise


@dataclass(frozen=True)
class ReplaySample:
  """One read-only observation extracted from a recording."""

  driver_set_speed_mps: float
  planner_speed_mps: float
  current_set_speed_mps: float
  vehicle_speed_mps: float
  policy_observed_at_s: float
  engagement_observed_at_s: float
  replayed_at_s: float
  factory_acc_ready: bool
  acc_engaged: bool
  manual_engagement_observed: bool
  auto_follow_enabled: bool
  follow_distance_bars: int
  manual_override: bool
  driver_stop: bool
  driver_cancelled: bool
  brake_pressed: bool
  driver_monitor_ok: bool
  faulted: bool
  # Set only from recorded events that actually invalidate engagement, not from
  # transient DM/fault policy inputs or inferred from the raw factory ACC bit.
  critical_dm_disengagement_observed: bool
  critical_fault_disengagement_observed: bool
  reconnected: bool


@dataclass(frozen=True)
class SetSpeedConfig:
  speed_step_mps: float
  minimum_set_speed_mps: float
  decrease_hysteresis_mps: float

  def __post_init__(self) -> None:
    values = (self.speed_step_mps, self.minimum_set_speed_mps, self.decrease_hysteresis_mps)
    if not all(math.isfinite(value) and value >= 0 for value in values):
      raise ValueError("set-speed configuration must be finite and nonnegative")
    if self.speed_step_mps <= 0:
      raise ValueError("speed_step_mps must be positive")


@dataclass(frozen=True)
class AutoFollowConfig:
  # Three ascending crossovers map speed to bar indexes 0, 1, 2 and 3.
  speed_bands_mps: tuple[float, float, float]
  lock_release_distance_mps: float

  def __post_init__(self) -> None:
    if len(self.speed_bands_mps) != 3:
      raise ValueError("exactly three Auto Follow speed bands are required")
    values = (*self.speed_bands_mps, self.lock_release_distance_mps)
    if not all(math.isfinite(value) and value >= 0 for value in values):
      raise ValueError("Auto Follow configuration must be finite and nonnegative")
    if any(lower >= upper for lower, upper in pairwise(self.speed_bands_mps)):
      raise ValueError("Auto Follow speed bands must be strictly ascending")


@dataclass(frozen=True)
class EngagementGuardConfig:
  max_policy_input_age_s: float
  max_engagement_observation_age_s: float

  def __post_init__(self) -> None:
    values = (self.max_policy_input_age_s, self.max_engagement_observation_age_s)
    if not all(math.isfinite(value) and value >= 0 for value in values):
      raise ValueError("engagement freshness limits must be finite and nonnegative")


class SetSpeedAction(Enum):
  INCREASE = "increase"
  DECREASE = "decrease"


class AutoFollowAction(Enum):
  INCREASE = "increase"
  DECREASE = "decrease"


class ReplayEligibility(Enum):
  INACTIVE = "inactive"
  PAUSED = "paused"
  ELIGIBLE = "eligible"


@dataclass(frozen=True)
class SetSpeedAdvisory:
  action: SetSpeedAction
  target_mps: float


@dataclass(frozen=True)
class AutoFollowAdvisory:
  action: AutoFollowAction
  target_bars: int


@dataclass(frozen=True)
class ReplayAdvisories:
  set_speed: SetSpeedAdvisory | None
  auto_follow: AutoFollowAdvisory | None


def _is_nonnegative_finite(value: float) -> bool:
  return math.isfinite(value) and value >= 0


def _observation_age_s(observed_at_s: float, replayed_at_s: float) -> float | None:
  if not _is_nonnegative_finite(observed_at_s) or not _is_nonnegative_finite(replayed_at_s):
    return None
  age_s = replayed_at_s - observed_at_s
  return age_s if age_s >= 0 else None


class ManualAccEngagementGuard:
  """Share manual opt-in and engagement verification between both policies.

  Policy-input problems pause an independently verified active engagement. They
  do not invent a disengagement or require another driver action. Loss or
  staleness of the factory engagement observation, cancellation, braking,
  reconnects and explicitly recorded critical disengagement events instead
  revoke the opt-in because continued engagement is unknown or invalidated.
  """

  def __init__(self, config: EngagementGuardConfig):
    self.config = config
    self._manual_engagement_confirmed = False

  def reset(self) -> None:
    self._manual_engagement_confirmed = False

  def update(self, sample: ReplaySample) -> ReplayEligibility:
    engagement_age_s = _observation_age_s(sample.engagement_observed_at_s, sample.replayed_at_s)
    engagement_is_fresh = engagement_age_s is not None and engagement_age_s <= self.config.max_engagement_observation_age_s
    engagement_is_lost = (
      sample.reconnected
      or sample.driver_cancelled
      or sample.brake_pressed
      or sample.critical_dm_disengagement_observed
      or sample.critical_fault_disengagement_observed
      or not sample.factory_acc_ready
      or not sample.acc_engaged
      or not engagement_is_fresh
    )
    if engagement_is_lost:
      self._manual_engagement_confirmed = False
      return ReplayEligibility.INACTIVE

    if sample.manual_engagement_observed:
      self._manual_engagement_confirmed = True
    if not self._manual_engagement_confirmed:
      return ReplayEligibility.INACTIVE

    policy_age_s = _observation_age_s(sample.policy_observed_at_s, sample.replayed_at_s)
    policy_inputs = (
      sample.driver_set_speed_mps,
      sample.planner_speed_mps,
      sample.current_set_speed_mps,
      sample.vehicle_speed_mps,
    )
    policy_is_valid = (
      policy_age_s is not None and policy_age_s <= self.config.max_policy_input_age_s and all(_is_nonnegative_finite(value) for value in policy_inputs)
    )
    policy_is_paused = not policy_is_valid or sample.manual_override or sample.driver_stop or not sample.driver_monitor_ok or sample.faulted
    return ReplayEligibility.PAUSED if policy_is_paused else ReplayEligibility.ELIGIBLE


class SetSpeedPolicy:
  """Stateful JVE-style target filtering and displayed-speed comparison."""

  def __init__(self, config: SetSpeedConfig):
    self.config = config
    self._last_planner_target_mps = 0.0

  def reset(self) -> None:
    """Clear state after disengagement or before an independent segment."""

    self._last_planner_target_mps = 0.0

  def decide(self, sample: ReplaySample) -> SetSpeedAdvisory | None:
    planner_target_mps = sample.planner_speed_mps
    if planner_target_mps > self._last_planner_target_mps:
      self._last_planner_target_mps = planner_target_mps
    elif planner_target_mps < self._last_planner_target_mps - self.config.decrease_hysteresis_mps:
      self._last_planner_target_mps = planner_target_mps

    steps_per_mps = 1.0 / self.config.speed_step_mps
    target_units = math.floor(min(sample.driver_set_speed_mps, self._last_planner_target_mps) * steps_per_mps)
    current_units = round(sample.current_set_speed_mps * steps_per_mps)
    minimum_units = round(self.config.minimum_set_speed_mps * steps_per_mps)

    if target_units < current_units and current_units > minimum_units:
      action = SetSpeedAction.DECREASE
    elif target_units > current_units:
      action = SetSpeedAction.INCREASE
    else:
      return None
    return SetSpeedAdvisory(action, target_units * self.config.speed_step_mps)


class AutoFollowPolicy:
  """Stateful speed-band selection with the JVE upper-bound band lock."""

  def __init__(self, config: AutoFollowConfig):
    self.config = config
    self._locked_band: int | None = None

  def reset(self) -> None:
    """Clear state after disengagement or before an independent segment."""

    self._locked_band = None

  def decide(self, sample: ReplaySample) -> AutoFollowAdvisory | None:
    if not sample.auto_follow_enabled:
      return None
    if isinstance(sample.follow_distance_bars, bool) or not isinstance(sample.follow_distance_bars, int):
      return None
    if not 0 <= sample.follow_distance_bars <= 3:
      return None

    target_band = bisect_right(self.config.speed_bands_mps, sample.vehicle_speed_mps)
    locked_band = self._locked_band
    if locked_band is not None:
      lock_speed_mps = 0.0 if locked_band == 0 else self.config.speed_bands_mps[locked_band - 1]
      if abs(lock_speed_mps - sample.vehicle_speed_mps) > self.config.lock_release_distance_mps:
        locked_band = None
        self._locked_band = None

    current_band = sample.follow_distance_bars
    # Band zero is falsy in the reference condition and therefore never blocks
    # a transition. Nonzero locks suppress changes to a different target band.
    if current_band != target_band and (locked_band is None or locked_band == 0 or locked_band == target_band):
      self._locked_band = target_band
      if current_band > target_band:
        action = AutoFollowAction.DECREASE
      else:
        action = AutoFollowAction.INCREASE
      return AutoFollowAdvisory(action, target_band)
    return None


class ReplayDecisionModel:
  """Apply one engagement decision to both offline advisory policies."""

  def __init__(self, set_speed_config: SetSpeedConfig, auto_follow_config: AutoFollowConfig, guard_config: EngagementGuardConfig):
    self.guard = ManualAccEngagementGuard(guard_config)
    self.set_speed_policy = SetSpeedPolicy(set_speed_config)
    self.auto_follow_policy = AutoFollowPolicy(auto_follow_config)

  def reset(self) -> None:
    self.guard.reset()
    self.set_speed_policy.reset()
    self.auto_follow_policy.reset()

  def decide(self, sample: ReplaySample) -> ReplayAdvisories:
    eligibility = self.guard.update(sample)
    if eligibility == ReplayEligibility.INACTIVE:
      self.set_speed_policy.reset()
      self.auto_follow_policy.reset()
    if eligibility != ReplayEligibility.ELIGIBLE:
      return ReplayAdvisories(None, None)
    return ReplayAdvisories(self.set_speed_policy.decide(sample), self.auto_follow_policy.decide(sample))
