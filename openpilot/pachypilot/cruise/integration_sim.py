"""Simulation-only wiring from ``CruisePolicy`` to a fake Pacifica factory ACC.

The fake interface exposes physical-unit readback and target application only. It
has no CAN, button, steering, engagement-command, or production-runtime API.
Only its explicit driver-engage method can engage the fake ACC. Driver inputs are
checked again by the fake interface when targets are applied, independently of
the policy and integration state.
"""

import math
from dataclasses import dataclass, replace
from enum import Enum

from openpilot.pachypilot.cruise.policy import (
  CruiseDecision,
  CruisePolicy,
  CruisePolicySample,
  TargetEligibility,
)
from openpilot.pachypilot.replay.policy import ReplayEligibility, ReplaySample


class IntegrationStatus(Enum):
  INACTIVE = "inactive"
  PAUSED = "paused"
  DRIVER_OVERRIDE = "driver_override"
  NO_CHANGE = "no_change"
  APPLIED = "applied"
  PENDING = "pending"
  TARGET_UNAPPLIED = "target_unapplied"


class TargetApplicationStatus(Enum):
  NOT_REQUESTED = "not_requested"
  APPLIED = "applied"
  ALREADY_APPLIED = "already_applied"
  PENDING = "pending"
  UNAPPLIED = "unapplied"
  DRIVER_PREEMPTED = "driver_preempted"


class FakeAccTargetStatus(Enum):
  NOT_REQUESTED = "not_requested"
  APPLIED = "applied"
  ALREADY_APPLIED = "already_applied"
  NOT_APPLIED = "not_applied"
  DRIVER_PREEMPTED = "driver_preempted"
  INVALID_TARGET = "invalid_target"


@dataclass(frozen=True)
class IntegrationConfig:
  max_readback_age_s: float = 0.5
  max_target_attempts: int = 3

  def __post_init__(self) -> None:
    if not math.isfinite(self.max_readback_age_s) or self.max_readback_age_s < 0:
      raise ValueError("readback age limit must be finite and nonnegative")
    if isinstance(self.max_target_attempts, bool) or not isinstance(self.max_target_attempts, int) or self.max_target_attempts < 1:
      raise ValueError("max_target_attempts must be a positive integer")


@dataclass(frozen=True)
class FakeAccReadback:
  observed_at_s: float
  engagement_observed_at_s: float
  driver_set_speed_mps: float
  current_set_speed_mps: float
  vehicle_speed_mps: float
  factory_acc_ready: bool
  acc_engaged: bool
  manual_engagement_observed: bool
  auto_follow_enabled: bool
  follow_distance_bars: int
  manual_override: bool = False
  driver_stop: bool = False
  driver_cancelled: bool = False
  brake_pressed: bool = False
  driver_monitor_ok: bool = True
  faulted: bool = False
  critical_dm_disengagement_observed: bool = False
  critical_fault_disengagement_observed: bool = False
  reconnected: bool = False
  gas_override: bool = False
  set_speed_override: bool = False
  follow_override: bool = False


@dataclass(frozen=True)
class FakeAccApplyResult:
  set_speed: FakeAccTargetStatus = FakeAccTargetStatus.NOT_REQUESTED
  auto_follow: FakeAccTargetStatus = FakeAccTargetStatus.NOT_REQUESTED


@dataclass(frozen=True)
class IntegrationResult:
  status: IntegrationStatus
  readback: FakeAccReadback
  decision: CruiseDecision
  set_speed: TargetApplicationStatus = TargetApplicationStatus.NOT_REQUESTED
  auto_follow: TargetApplicationStatus = TargetApplicationStatus.NOT_REQUESTED


@dataclass
class _PendingTarget:
  value: float | int
  attempts: int = 0


def _valid_time(now_s: float) -> None:
  if not math.isfinite(now_s) or now_s < 0:
    raise ValueError("simulation time must be finite and nonnegative")


def _valid_speed(value: float) -> bool:
  return math.isfinite(value) and value >= 0


def _valid_bars(value: int) -> bool:
  return not isinstance(value, bool) and isinstance(value, int) and 0 <= value <= 3


class FakePacificaAcc:
  """A physical-unit fake ACC with independent driver-precedence checks.

  ``application_enabled`` is failure injection for tests. Disabling it accepts
  requests without changing live target state, allowing bounded-retry behavior
  to be exercised without emulating button presses or vehicle messages.
  """

  def __init__(
    self,
    *,
    current_set_speed_mps: float = 20.0,
    driver_set_speed_mps: float = 40.0,
    vehicle_speed_mps: float = 25.0,
    follow_distance_bars: int = 0,
    auto_follow_enabled: bool = True,
  ):
    values = (current_set_speed_mps, driver_set_speed_mps, vehicle_speed_mps)
    if not all(_valid_speed(value) for value in values):
      raise ValueError("fake ACC speeds must be finite and nonnegative")
    if not _valid_bars(follow_distance_bars):
      raise ValueError("follow distance must be an integer from 0 through 3")

    self.current_set_speed_mps = current_set_speed_mps
    self.driver_set_speed_mps = driver_set_speed_mps
    self.vehicle_speed_mps = vehicle_speed_mps
    self.follow_distance_bars = follow_distance_bars
    self.auto_follow_enabled = auto_follow_enabled
    self.factory_acc_ready = True
    self.acc_engaged = False
    self.application_enabled = True
    self.command_attempts = 0

    self.manual_override = False
    self.driver_stop = False
    self.driver_cancelled = False
    self.brake_pressed = False
    self.driver_monitor_ok = True
    self.faulted = False
    self.critical_dm_disengagement_observed = False
    self.critical_fault_disengagement_observed = False
    self.reconnected = False
    self.gas_override = False
    self.set_speed_override = False
    self.follow_override = False
    self._manual_engagement_observed = False
    self._cached_readback = self._snapshot(0.0, 0.0)

  def _snapshot(self, observed_at_s: float, engagement_observed_at_s: float) -> FakeAccReadback:
    return FakeAccReadback(
      observed_at_s=observed_at_s,
      engagement_observed_at_s=engagement_observed_at_s,
      driver_set_speed_mps=self.driver_set_speed_mps,
      current_set_speed_mps=self.current_set_speed_mps,
      vehicle_speed_mps=self.vehicle_speed_mps,
      factory_acc_ready=self.factory_acc_ready,
      acc_engaged=self.acc_engaged,
      manual_engagement_observed=self._manual_engagement_observed,
      auto_follow_enabled=self.auto_follow_enabled,
      follow_distance_bars=self.follow_distance_bars,
      manual_override=self.manual_override,
      driver_stop=self.driver_stop,
      driver_cancelled=self.driver_cancelled,
      brake_pressed=self.brake_pressed,
      driver_monitor_ok=self.driver_monitor_ok,
      faulted=self.faulted,
      critical_dm_disengagement_observed=self.critical_dm_disengagement_observed,
      critical_fault_disengagement_observed=self.critical_fault_disengagement_observed,
      reconnected=self.reconnected,
      gas_override=self.gas_override,
      set_speed_override=self.set_speed_override,
      follow_override=self.follow_override,
    )

  def readback(self, now_s: float, *, fresh: bool = True) -> FakeAccReadback:
    """Return target readback; ``fresh=False`` replays the preceding snapshot.

    Engagement presence is observed independently at every call. Consequently,
    stale target readback pauses policy input without fabricating a loss of the
    separately verified engagement signal.
    """

    _valid_time(now_s)
    if fresh:
      self._cached_readback = self._snapshot(now_s, now_s)
      self._manual_engagement_observed = False
      self.driver_cancelled = False
      self.critical_dm_disengagement_observed = False
      self.critical_fault_disengagement_observed = False
      self.reconnected = False
      return self._cached_readback
    return replace(self._cached_readback, engagement_observed_at_s=now_s)

  def driver_engage(self, now_s: float) -> bool:
    """Manually engage the fake ACC; integration never calls this method."""

    _valid_time(now_s)
    if not self.factory_acc_ready or self.brake_pressed or self.driver_cancelled or self.faulted:
      return False
    self.acc_engaged = True
    self._manual_engagement_observed = True
    return True

  def driver_brake(self, now_s: float, pressed: bool = True) -> None:
    _valid_time(now_s)
    self.brake_pressed = pressed
    if pressed:
      self.acc_engaged = False

  def driver_cancel(self, now_s: float) -> None:
    _valid_time(now_s)
    self.driver_cancelled = True
    self.acc_engaged = False

  def set_driver_overrides(
    self,
    *,
    manual: bool | None = None,
    gas: bool | None = None,
    set_speed: bool | None = None,
    follow: bool | None = None,
  ) -> None:
    if manual is not None:
      self.manual_override = manual
    if gas is not None:
      self.gas_override = gas
    if set_speed is not None:
      self.set_speed_override = set_speed
    if follow is not None:
      self.follow_override = follow

  def set_vehicle_speed(self, vehicle_speed_mps: float) -> None:
    if not _valid_speed(vehicle_speed_mps):
      raise ValueError("vehicle speed must be finite and nonnegative")
    self.vehicle_speed_mps = vehicle_speed_mps

  def set_driver_set_speed(self, driver_set_speed_mps: float) -> None:
    if not _valid_speed(driver_set_speed_mps):
      raise ValueError("driver set speed must be finite and nonnegative")
    self.driver_set_speed_mps = driver_set_speed_mps

  def _common_driver_preemption(self) -> bool:
    return (
      not self.factory_acc_ready
      or not self.acc_engaged
      or self.manual_override
      or self.driver_stop
      or self.driver_cancelled
      or self.brake_pressed
      or not self.driver_monitor_ok
      or self.faulted
      or self.critical_dm_disengagement_observed
      or self.critical_fault_disengagement_observed
      or self.reconnected
    )

  def request_targets(
    self,
    *,
    set_speed_mps: float | None = None,
    follow_distance_bars: int | None = None,
  ) -> FakeAccApplyResult:
    """Apply physical targets unless the live driver state preempts them."""

    if set_speed_mps is None and follow_distance_bars is None:
      return FakeAccApplyResult()
    self.command_attempts += 1
    common_preempted = self._common_driver_preemption()
    speed_preempted = common_preempted or self.gas_override or self.set_speed_override
    follow_preempted = common_preempted or self.follow_override

    speed_status = FakeAccTargetStatus.NOT_REQUESTED
    follow_status = FakeAccTargetStatus.NOT_REQUESTED
    if set_speed_mps is not None:
      if speed_preempted:
        speed_status = FakeAccTargetStatus.DRIVER_PREEMPTED
      elif not _valid_speed(set_speed_mps) or set_speed_mps > self.driver_set_speed_mps:
        speed_status = FakeAccTargetStatus.INVALID_TARGET
      elif set_speed_mps == self.current_set_speed_mps:
        speed_status = FakeAccTargetStatus.ALREADY_APPLIED
      elif not self.application_enabled:
        speed_status = FakeAccTargetStatus.NOT_APPLIED
      else:
        self.current_set_speed_mps = set_speed_mps
        speed_status = FakeAccTargetStatus.APPLIED

    if follow_distance_bars is not None:
      if follow_preempted:
        follow_status = FakeAccTargetStatus.DRIVER_PREEMPTED
      elif not _valid_bars(follow_distance_bars):
        follow_status = FakeAccTargetStatus.INVALID_TARGET
      elif follow_distance_bars == self.follow_distance_bars:
        follow_status = FakeAccTargetStatus.ALREADY_APPLIED
      elif not self.application_enabled:
        follow_status = FakeAccTargetStatus.NOT_APPLIED
      else:
        self.follow_distance_bars = follow_distance_bars
        follow_status = FakeAccTargetStatus.APPLIED

    return FakeAccApplyResult(speed_status, follow_status)


class PacificaCruiseIntegration:
  """Pass existing policy targets to ``FakePacificaAcc`` with bounded retries."""

  def __init__(self, policy: CruisePolicy, acc: FakePacificaAcc, config: IntegrationConfig | None = None):
    self.policy = policy
    self.acc = acc
    self.config = config or IntegrationConfig()
    self._pending_set_speed: _PendingTarget | None = None
    self._pending_auto_follow: _PendingTarget | None = None
    self._failed_set_speed: float | None = None
    self._failed_auto_follow: int | None = None

  def reset(self) -> None:
    """Reset adapter/policy state without engaging or disengaging the fake ACC."""

    self.policy.reset()
    self._clear_all_targets()

  def _clear_all_targets(self) -> None:
    self._pending_set_speed = None
    self._pending_auto_follow = None
    self._failed_set_speed = None
    self._failed_auto_follow = None

  def _clear_driver_preempted_targets(self, readback: FakeAccReadback) -> None:
    common = (
      not readback.factory_acc_ready
      or not readback.acc_engaged
      or readback.manual_override
      or readback.driver_stop
      or readback.driver_cancelled
      or readback.brake_pressed
      or not readback.driver_monitor_ok
      or readback.faulted
      or readback.critical_dm_disengagement_observed
      or readback.critical_fault_disengagement_observed
      or readback.reconnected
    )
    if common:
      self._clear_all_targets()
    if readback.gas_override or readback.set_speed_override:
      self._pending_set_speed = None
      self._failed_set_speed = None
    if readback.follow_override:
      self._pending_auto_follow = None
      self._failed_auto_follow = None

  @staticmethod
  def _policy_sample(
    readback: FakeAccReadback,
    now_s: float,
    planner_speeds_mps: tuple[float, ...],
    planner_accels_mps2: tuple[float, ...],
    allow_throttle: bool,
    selected_curve_speed_limit_mps: float | None,
  ) -> CruisePolicySample:
    replay = ReplaySample(
      driver_set_speed_mps=readback.driver_set_speed_mps,
      planner_speed_mps=planner_speeds_mps[0] if planner_speeds_mps else 0.0,
      current_set_speed_mps=readback.current_set_speed_mps,
      vehicle_speed_mps=readback.vehicle_speed_mps,
      policy_observed_at_s=readback.observed_at_s,
      engagement_observed_at_s=readback.engagement_observed_at_s,
      replayed_at_s=now_s,
      factory_acc_ready=readback.factory_acc_ready,
      acc_engaged=readback.acc_engaged,
      manual_engagement_observed=readback.manual_engagement_observed,
      auto_follow_enabled=readback.auto_follow_enabled,
      follow_distance_bars=readback.follow_distance_bars,
      manual_override=readback.manual_override,
      driver_stop=readback.driver_stop,
      driver_cancelled=readback.driver_cancelled,
      brake_pressed=readback.brake_pressed,
      driver_monitor_ok=readback.driver_monitor_ok,
      faulted=readback.faulted,
      critical_dm_disengagement_observed=readback.critical_dm_disengagement_observed,
      critical_fault_disengagement_observed=readback.critical_fault_disengagement_observed,
      reconnected=readback.reconnected,
    )
    return CruisePolicySample(
      replay=replay,
      planner_speeds_mps=planner_speeds_mps,
      planner_accels_mps2=planner_accels_mps2,
      allow_throttle=allow_throttle,
      selected_curve_speed_limit_mps=selected_curve_speed_limit_mps,
      gas_override=readback.gas_override,
      set_speed_override=readback.set_speed_override,
      follow_override=readback.follow_override,
    )

  def step(
    self,
    now_s: float,
    *,
    planner_speeds_mps: tuple[float, ...],
    planner_accels_mps2: tuple[float, ...],
    allow_throttle: bool,
    selected_curve_speed_limit_mps: float | None = None,
    fresh_readback: bool = True,
  ) -> IntegrationResult:
    _valid_time(now_s)
    readback = self.acc.readback(now_s, fresh=fresh_readback)
    if readback.manual_engagement_observed:
      self._clear_all_targets()
    self._clear_driver_preempted_targets(readback)

    sample = self._policy_sample(
      readback,
      now_s,
      planner_speeds_mps,
      planner_accels_mps2,
      allow_throttle,
      selected_curve_speed_limit_mps,
    )
    decision = self.policy.decide(sample)
    if decision.eligibility == ReplayEligibility.INACTIVE:
      self._clear_all_targets()
      return IntegrationResult(IntegrationStatus.INACTIVE, readback, decision)

    readback_age_s = now_s - readback.observed_at_s
    readback_stale = not math.isfinite(readback_age_s) or readback_age_s < 0 or readback_age_s > self.config.max_readback_age_s
    if readback_stale or decision.eligibility == ReplayEligibility.PAUSED:
      return IntegrationResult(IntegrationStatus.PAUSED, readback, decision)

    speed_target = decision.set_speed.target.target_mps if decision.set_speed.target is not None else None
    follow_target = decision.auto_follow.target.target_bars if decision.auto_follow.target is not None else None
    if decision.set_speed.eligibility != TargetEligibility.ELIGIBLE:
      self._pending_set_speed = None
      self._failed_set_speed = None
      speed_target = None
    if decision.auto_follow.eligibility != TargetEligibility.ELIGIBLE:
      self._pending_auto_follow = None
      self._failed_auto_follow = None
      follow_target = None

    request_speed = self._prepare_target(speed_target, readback.current_set_speed_mps, "set_speed")
    follow_request = self._prepare_target(follow_target, readback.follow_distance_bars, "auto_follow")
    request_follow = None if follow_request is None else int(follow_request)
    applied = self.acc.request_targets(set_speed_mps=request_speed, follow_distance_bars=request_follow)
    speed_status = self._finish_target(speed_target, readback.current_set_speed_mps, request_speed, applied.set_speed, "set_speed")
    follow_status = self._finish_target(follow_target, readback.follow_distance_bars, request_follow, applied.auto_follow, "auto_follow")
    status = self._overall_status(decision, speed_status, follow_status)
    return IntegrationResult(status, readback, decision, speed_status, follow_status)

  def _pending(self, feature: str) -> _PendingTarget | None:
    return self._pending_set_speed if feature == "set_speed" else self._pending_auto_follow

  def _set_pending(self, feature: str, pending: _PendingTarget | None) -> None:
    if feature == "set_speed":
      self._pending_set_speed = pending
    else:
      self._pending_auto_follow = pending

  def _failed(self, feature: str) -> float | int | None:
    return self._failed_set_speed if feature == "set_speed" else self._failed_auto_follow

  def _set_failed(self, feature: str, value: float | int | None) -> None:
    if feature == "set_speed":
      self._failed_set_speed = value
    else:
      self._failed_auto_follow = None if value is None else int(value)

  def _prepare_target(self, target: float | int | None, current: float | int, feature: str) -> float | int | None:
    if target is None:
      self._set_pending(feature, None)
      self._set_failed(feature, None)
      return None
    if target == current:
      self._set_pending(feature, None)
      self._set_failed(feature, None)
      return None

    failed = self._failed(feature)
    if failed is not None:
      if failed == target:
        return None
      self._set_failed(feature, None)

    pending = self._pending(feature)
    if pending is None or pending.value != target:
      pending = _PendingTarget(target)
      self._set_pending(feature, pending)
    if pending.attempts >= self.config.max_target_attempts:
      self._set_failed(feature, target)
      self._set_pending(feature, None)
      return None
    return target

  def _finish_target(
    self,
    target: float | int | None,
    current: float | int,
    requested: float | int | None,
    applied: FakeAccTargetStatus,
    feature: str,
  ) -> TargetApplicationStatus:
    if target is None:
      return TargetApplicationStatus.NOT_REQUESTED
    if target == current or applied in (FakeAccTargetStatus.APPLIED, FakeAccTargetStatus.ALREADY_APPLIED):
      self._set_pending(feature, None)
      self._set_failed(feature, None)
      return TargetApplicationStatus.ALREADY_APPLIED if target == current else TargetApplicationStatus.APPLIED
    if applied == FakeAccTargetStatus.DRIVER_PREEMPTED:
      self._set_pending(feature, None)
      self._set_failed(feature, None)
      return TargetApplicationStatus.DRIVER_PREEMPTED
    if self._failed(feature) == target:
      return TargetApplicationStatus.UNAPPLIED
    if requested is None:
      return TargetApplicationStatus.UNAPPLIED

    pending = self._pending(feature)
    assert pending is not None
    pending.attempts += 1
    if pending.attempts >= self.config.max_target_attempts:
      self._set_failed(feature, target)
      self._set_pending(feature, None)
      return TargetApplicationStatus.UNAPPLIED
    return TargetApplicationStatus.PENDING

  @staticmethod
  def _overall_status(
    decision: CruiseDecision,
    speed_status: TargetApplicationStatus,
    follow_status: TargetApplicationStatus,
  ) -> IntegrationStatus:
    statuses = (speed_status, follow_status)
    if TargetApplicationStatus.UNAPPLIED in statuses:
      return IntegrationStatus.TARGET_UNAPPLIED
    if TargetApplicationStatus.PENDING in statuses:
      return IntegrationStatus.PENDING
    if TargetApplicationStatus.APPLIED in statuses:
      return IntegrationStatus.APPLIED
    if TargetApplicationStatus.DRIVER_PREEMPTED in statuses or TargetEligibility.DRIVER_OVERRIDE in (
      decision.set_speed.eligibility,
      decision.auto_follow.eligibility,
    ):
      return IntegrationStatus.DRIVER_OVERRIDE
    return IntegrationStatus.NO_CHANGE
