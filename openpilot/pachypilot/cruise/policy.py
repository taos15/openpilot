"""Directly testable JVE set-speed, Auto Follow and Eco target policy.

This module returns physical-unit targets and eligibility only: no button
actions, CAN messages, parameter writes, engagement changes, or actuator commands.

Source references are JVE 65b85054245b4acb05ff933d266999439376ed18 (January)
and e72ca1acff6feb3833925f32a91e73ceaeacd3f1 (April), inspected in
``carcontroller.py``. The implementation reuses the isolated replay guard and
pure source references rather than maintaining a second hybrid/Eco model.

January Auto Follow holds automatic gap changes while braking above 3 mph and
allows them at or below that speed (8bd1fb89 and ccaac7cb). That brake-dependent
behavior is independently modeled by ``AutoFollowTargetPolicy``. The integrated
``CruisePolicy`` retains the stricter replay engagement guard: any driver brake
is a common engagement interruption and produces no targets. The independent
model therefore does not imply that integrated policy commands during braking.
April changes only the negative future-acceleration extension clip from 3 mph
to 6 mph. Both are explicit configuration, not a claim that April braking has
been validated or selected for a vehicle. The caller supplies all vehicle tuning.

``selected_curve_speed_limit_mps`` is the output of exactly one already selected
curve policy. This component never evaluates a second curve policy or combines
a speed cap with an acceleration offset. If no curve policy is selected, use
``None``. The cap is applied after JVE future-speed filtering and Eco limiting.
"""

import math
from dataclasses import dataclass
from enum import Enum

from openpilot.pachypilot.replay.policy import (
  AutoFollowConfig,
  AutoFollowPolicy,
  EngagementGuardConfig,
  ManualAccEngagementGuard,
  ReplayEligibility,
  ReplaySample,
)
from openpilot.pachypilot.replay.reference import JveHybridConfig, JveHybridSample, jve_hybrid_reference

MPH_TO_MPS = 0.44704
JANUARY_AUTO_FOLLOW_BRAKE_HOLD_SPEED_MPS = 3.0 * MPH_TO_MPS
JANUARY_MAX_FUTURE_DECEL_MPS = 3.0 * MPH_TO_MPS
APRIL_MAX_FUTURE_DECEL_MPS = 6.0 * MPH_TO_MPS  # Reference only; comparison/validation pending.


@dataclass(frozen=True)
class CruisePolicyConfig:
  hybrid: JveHybridConfig
  auto_follow: AutoFollowConfig
  engagement: EngagementGuardConfig
  auto_follow_brake_hold_speed_mps: float = JANUARY_AUTO_FOLLOW_BRAKE_HOLD_SPEED_MPS

  def __post_init__(self) -> None:
    if not math.isfinite(self.auto_follow_brake_hold_speed_mps) or self.auto_follow_brake_hold_speed_mps < 0:
      raise ValueError("Auto Follow brake-hold speed must be finite and nonnegative")


@dataclass(frozen=True)
class CruisePolicySample:
  """One policy observation; speeds are m/s and accelerations are m/s².

  ``ReplaySample.manual_override`` is a common pause. The three explicit
  override fields below are independent so one driver action need not suppress
  an unrelated target. Gas and set-speed overrides affect only automatic set
  speed; a follow override affects only Auto Follow. Braking remains a common
  engagement interruption through the replay guard.
  """

  replay: ReplaySample
  planner_speeds_mps: tuple[float, ...]
  planner_accels_mps2: tuple[float, ...]
  allow_throttle: bool
  selected_curve_speed_limit_mps: float | None = None
  gas_override: bool = False
  set_speed_override: bool = False
  follow_override: bool = False


class TargetEligibility(Enum):
  ELIGIBLE = "eligible"  # A physical target is present.
  DISABLED = "disabled"  # The feature is disabled by selection.
  INACTIVE = "inactive"  # Engagement is absent or invalidated.
  PAUSED = "paused"  # Temporarily unavailable; state is retained.
  DRIVER_OVERRIDE = "driver_override"  # This feature is held by its driver override.
  UNACHIEVABLE = "unachievable"  # An upper cap is below the factory minimum; no target.


@dataclass(frozen=True)
class SetSpeedTarget:
  target_mps: float
  driver_cap_mps: float
  selected_curve_speed_limit_mps: float | None


@dataclass(frozen=True)
class SetSpeedDecision:
  eligibility: TargetEligibility
  target: SetSpeedTarget | None = None


@dataclass(frozen=True)
class AutoFollowTarget:
  target_bars: int


@dataclass(frozen=True)
class AutoFollowDecision:
  eligibility: TargetEligibility
  target: AutoFollowTarget | None = None


@dataclass(frozen=True)
class CruiseDecision:
  eligibility: ReplayEligibility
  set_speed: SetSpeedDecision
  auto_follow: AutoFollowDecision


def _base_eligibility(eligibility: ReplayEligibility) -> TargetEligibility:
  if eligibility == ReplayEligibility.ELIGIBLE:
    return TargetEligibility.ELIGIBLE
  if eligibility == ReplayEligibility.INACTIVE:
    return TargetEligibility.INACTIVE
  return TargetEligibility.PAUSED


def _inactive_decisions(eligibility: ReplayEligibility) -> CruiseDecision:
  target_eligibility = _base_eligibility(eligibility)
  return CruiseDecision(
    eligibility,
    SetSpeedDecision(target_eligibility),
    AutoFollowDecision(target_eligibility),
  )


def _valid_bars(value) -> bool:
  return not isinstance(value, bool) and isinstance(value, int) and 0 <= value <= 3


def _valid_hybrid_inputs(sample: CruisePolicySample) -> bool:
  speeds = sample.planner_speeds_mps
  accels = sample.planner_accels_mps2
  if not all(math.isfinite(value) and value >= 0 for value in speeds):
    return False
  if not all(math.isfinite(value) for value in accels):
    return False
  if speeds and not accels:
    return False
  curve_limit = sample.selected_curve_speed_limit_mps
  return curve_limit is None or (math.isfinite(curve_limit) and curve_limit >= 0)


class AutoFollowTargetPolicy:
  """Independently model JVE speed bands and January brake/gap behavior.

  This lower-level policy can return a low-speed target while its explicit
  ``brake_pressed`` argument is true. ``CruisePolicy`` additionally requires
  its common engagement guard to be eligible, so integrated driver braking
  suppresses this decision along with set speed.
  """

  def __init__(self, config: AutoFollowConfig, brake_hold_speed_mps: float):
    if not math.isfinite(brake_hold_speed_mps) or brake_hold_speed_mps < 0:
      raise ValueError("Auto Follow brake-hold speed must be finite and nonnegative")
    self.brake_hold_speed_mps = brake_hold_speed_mps
    self._policy = AutoFollowPolicy(config)

  def reset(self) -> None:
    self._policy.reset()

  def decide(self, sample: ReplaySample, *, brake_pressed: bool = False) -> AutoFollowDecision:
    if not sample.auto_follow_enabled:
      return AutoFollowDecision(TargetEligibility.DISABLED)
    if not _valid_bars(sample.follow_distance_bars):
      return AutoFollowDecision(TargetEligibility.PAUSED)
    if brake_pressed and sample.vehicle_speed_mps > self.brake_hold_speed_mps:
      return AutoFollowDecision(TargetEligibility.DRIVER_OVERRIDE)

    advisory = self._policy.decide(sample)
    # A locked or already-selected band is still a valid physical target. It is
    # not converted into a directional button action here.
    target_bars = advisory.target_bars if advisory is not None else sample.follow_distance_bars
    return AutoFollowDecision(TargetEligibility.ELIGIBLE, AutoFollowTarget(target_bars))


class CruisePolicy:
  """Stateful, side-effect-free target selection for one verified ACC engagement."""

  def __init__(self, config: CruisePolicyConfig):
    self.config = config
    self._guard = ManualAccEngagementGuard(config.engagement)
    self._auto_follow = AutoFollowTargetPolicy(config.auto_follow, config.auto_follow_brake_hold_speed_mps)
    self._previous_target_mps = 0.0

  def reset(self) -> None:
    self._guard.reset()
    self._auto_follow.reset()
    self._previous_target_mps = 0.0

  def decide(self, sample: CruisePolicySample) -> CruiseDecision:
    eligibility = self._guard.update(sample.replay)
    if eligibility == ReplayEligibility.INACTIVE:
      self._auto_follow.reset()
      self._previous_target_mps = 0.0
    if eligibility != ReplayEligibility.ELIGIBLE:
      return _inactive_decisions(eligibility)

    auto_follow = self._decide_auto_follow(sample)
    set_speed = self._decide_set_speed(sample)
    return CruiseDecision(eligibility, set_speed, auto_follow)

  def _decide_auto_follow(self, sample: CruisePolicySample) -> AutoFollowDecision:
    if sample.follow_override:
      return AutoFollowDecision(TargetEligibility.DRIVER_OVERRIDE)
    return self._auto_follow.decide(sample.replay, brake_pressed=sample.replay.brake_pressed)

  def _decide_set_speed(self, sample: CruisePolicySample) -> SetSpeedDecision:
    if sample.gas_override or sample.set_speed_override:
      return SetSpeedDecision(TargetEligibility.DRIVER_OVERRIDE)
    if not _valid_hybrid_inputs(sample):
      return SetSpeedDecision(TargetEligibility.PAUSED)

    replay = sample.replay
    hybrid_config = self.config.hybrid
    round_to_unit = hybrid_config.display_round_to_unit
    display_unit_mps = hybrid_config.display_unit_mps
    minimum_mps = round(hybrid_config.minimum_set_speed_mps * round_to_unit) * display_unit_mps
    driver_cap_mps = math.floor(replay.driver_set_speed_mps * round_to_unit) * display_unit_mps
    curve_limit = sample.selected_curve_speed_limit_mps
    curve_cap_mps = None if curve_limit is None else math.floor(curve_limit * round_to_unit) * display_unit_mps

    # The factory minimum and upper caps must have a nonempty intersection.
    # Never surface a sub-minimum target or advance filter state when no target
    # can satisfy all constraints. Other features retain independent decisions.
    if driver_cap_mps < minimum_mps or (curve_cap_mps is not None and curve_cap_mps < minimum_mps):
      return SetSpeedDecision(TargetEligibility.UNACHIEVABLE)

    reference = jve_hybrid_reference(
      JveHybridSample(
        planner_speeds_mps=sample.planner_speeds_mps,
        planner_accels_mps2=sample.planner_accels_mps2,
        allow_throttle=sample.allow_throttle,
        vehicle_speed_mps=replay.vehicle_speed_mps,
        driver_set_speed_mps=replay.driver_set_speed_mps,
        current_set_speed_mps=replay.current_set_speed_mps,
        previous_target_mps=self._previous_target_mps,
      ),
      hybrid_config,
    )
    self._previous_target_mps = reference.filtered_target_mps

    target_mps = max(minimum_mps, reference.target_mps)
    target_mps = min(target_mps, driver_cap_mps)
    if curve_cap_mps is not None:
      target_mps = min(target_mps, curve_cap_mps)

    return SetSpeedDecision(
      TargetEligibility.ELIGIBLE,
      SetSpeedTarget(target_mps, driver_cap_mps, curve_limit),
    )
