"""Bridge verified factory ACC observations and the JVE cruise policy."""

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Protocol

from opendbc.car.chrysler.values import CAR
from opendbc.car.structs import car
from openpilot.pachypilot.cruise.driver_session import FRESHNESS_NS, DriverCruiseSession
from openpilot.pachypilot.cruise.policy import CruisePolicy, CruisePolicySample
from openpilot.pachypilot.cruise.settings import CURVE_CONFIG, CruiseSettings
from openpilot.pachypilot.replay.policy import ReplaySample
from openpilot.pachypilot.replay.reference import JveCurveSample, JveCurveStatus, jve_curve_reference

NS_PER_SECOND = 1_000_000_000
GAP_LONG_PRESS_NS = 500_000_000  # yellow: 50 controller frames at 100 Hz


class AccReadback(Protocol):
  @property
  def observed_at_ns(self) -> int: ...
  @property
  def follow_distance_bars(self) -> int: ...
  @property
  def manual_speed_pressed(self) -> bool: ...
  @property
  def manual_gap_pressed(self) -> bool: ...
  @property
  def manual_cancel_pressed(self) -> bool: ...
  @property
  def manual_engage_pressed(self) -> bool: ...
  @property
  def manual_main_pressed(self) -> bool: ...
  @property
  def observed_set_speed_mps(self) -> float: ...


def supports_pacifica_features(cp: car.CarParams) -> bool:
  """Use opendbc's resolved platform, not a second vehicle identification rule."""
  return (
    cp.carFingerprint == CAR.CHRYSLER_PACIFICA_2019_HYBRID
    and cp.brand == "chrysler"
    and cp.pcmCruise
    and not (cp.passive or cp.dashcamOnly or cp.openpilotLongitudinalControl or cp.notCar)
  )


def has_pacifica_activation_evidence(cp: car.CarParams) -> bool:
  """Keep the actuation guard separate from whether openpilot recognized the car."""
  return (
    cp.fingerprintSource == car.CarParams.FingerprintSource.fw
    and not cp.fuzzyFingerprint
    and {'eps', 'fwdRadar'}.issubset(str(fw.ecu) for fw in cp.carFw if fw.fwVersion)
  )


@dataclass(frozen=True)
class CruiseTargets:
  speed_mps: float | None = None
  gap_bars: int | None = None


class LiveCruise:
  def __init__(self, settings: CruiseSettings):
    self._session = DriverCruiseSession()
    self._settings = settings
    self._policy = CruisePolicy(settings.policy_config())
    self._gap_press_at_ns: int | None = None
    self._previous_gap_pressed: bool | None = None
    self._auto_follow = settings.auto_follow
    self._ready_to_adjust = False

  def configure(self, settings: CruiseSettings) -> None:
    if settings == self._settings:
      return
    if settings.auto_follow != self._settings.auto_follow:
      self._auto_follow = settings.auto_follow
    self._settings = settings
    self._policy = CruisePolicy(settings.policy_config())

  def reset(self) -> None:
    self._session.reset()
    self._policy.reset()
    self._gap_press_at_ns = None
    self._previous_gap_pressed = None
    self._ready_to_adjust = False

  def update(
    self,
    *,
    cs: car.CarState,
    readback: AccReadback | None,
    now_ns: int,
    policy_at_ns: int,
    speeds: Sequence[float],
    accels: Sequence[float],
    throttle_probability: float,
    desired_curvature: float,
    app_active: bool,
    driver_monitor_ok: bool,
    safety_ok: bool,
    stock_request: bool,
  ) -> CruiseTargets:
    if readback is None or not cs.canValid or cs.canTimeout or not 0 <= now_ns - readback.observed_at_ns <= FRESHNESS_NS:
      self.reset()
      return CruiseTargets()

    stock = cs.cruiseState
    revoked = bool(
      not stock.available
      or stock.nonAdaptive
      or cs.brakePressed
      or cs.regenBraking
      or readback.manual_cancel_pressed
      or readback.manual_main_pressed
      or cs.accFaulted
      or not driver_monitor_ok
      or (self._ready_to_adjust and (not app_active or not safety_ok))
    )
    if revoked:
      self._gap_press_at_ns = None
      self._previous_gap_pressed = None
    elif readback.manual_gap_pressed:
      if self._previous_gap_pressed is False:
        self._gap_press_at_ns = readback.observed_at_ns
      self._previous_gap_pressed = True
    else:
      self._previous_gap_pressed = False
    if not revoked and not readback.manual_gap_pressed and self._gap_press_at_ns is not None:
      if self._auto_follow:
        if readback.observed_at_ns - self._gap_press_at_ns < GAP_LONG_PRESS_NS:
          self._auto_follow = False
      elif self._settings.auto_follow and readback.observed_at_ns - self._gap_press_at_ns >= GAP_LONG_PRESS_NS:
        self._auto_follow = True
      self._gap_press_at_ns = None

    ceiling = self._session.update(
      now_ns=now_ns,
      observed_at_ns=readback.observed_at_ns,
      active=stock.enabled,
      revoked=revoked,
      engage_pressed=readback.manual_engage_pressed,
      speed_pressed=readback.manual_speed_pressed,
      set_speed_mps=readback.observed_set_speed_mps,
    )
    if ceiling is None:
      self._policy.reset()
      if revoked or not stock.enabled:
        self._ready_to_adjust = False
      return CruiseTargets()
    if not app_active or not safety_ok:
      return CruiseTargets()
    self._ready_to_adjust = True
    if stock_request or not 0 <= now_ns - policy_at_ns <= FRESHNESS_NS:
      return CruiseTargets()
    if not speeds or len(speeds) != len(accels) or not 0.0 <= throttle_probability <= 1.0:
      return CruiseTargets()
    if (
      not math.isfinite(cs.vEgo)
      or cs.vEgo < 0
      or not math.isfinite(desired_curvature)
      or not all(math.isfinite(v) and v >= 0 for v in speeds)
      or not all(math.isfinite(a) for a in accels)
    ):
      return CruiseTargets()

    curve = jve_curve_reference(JveCurveSample(self._settings.slow_in_curves, False, cs.vEgo, desired_curvature), CURVE_CONFIG)
    if curve.status == JveCurveStatus.UNSUPPORTED_NEGATIVE_LATERAL_ACCEL:
      return CruiseTargets()
    decision = self._policy.decide(
      CruisePolicySample(
        replay=ReplaySample(
          driver_set_speed_mps=ceiling,
          planner_speed_mps=speeds[0],
          current_set_speed_mps=readback.observed_set_speed_mps,
          vehicle_speed_mps=cs.vEgo,
          policy_observed_at_s=policy_at_ns / NS_PER_SECOND,
          engagement_observed_at_s=readback.observed_at_ns / NS_PER_SECOND,
          replayed_at_s=now_ns / NS_PER_SECOND,
          factory_acc_ready=stock.available,
          acc_engaged=stock.enabled,
          manual_engagement_observed=True,  # DriverCruiseSession verified the edge and the driver input.
          auto_follow_enabled=self._auto_follow,
          follow_distance_bars=readback.follow_distance_bars,
          manual_override=readback.manual_gap_pressed or readback.manual_speed_pressed or cs.gasPressed,
          driver_stop=cs.standstill or stock.standstill,
          driver_cancelled=readback.manual_cancel_pressed,
          brake_pressed=cs.brakePressed,
          driver_monitor_ok=driver_monitor_ok,
          faulted=cs.accFaulted,
          critical_dm_disengagement_observed=False,
          critical_fault_disengagement_observed=False,
          reconnected=False,
        ),
        planner_speeds_mps=tuple(speeds),
        planner_accels_mps2=tuple(accels),
        allow_throttle=throttle_probability > 0.4 or cs.vEgo <= 2.5,  # yellow coasting gate
        selected_curve_speed_limit_mps=curve.speed_limit_mps,
      )
    )
    speed = decision.set_speed.target
    gap = decision.auto_follow.target
    return CruiseTargets(speed.target_mps if speed else None, gap.target_bars if gap else None)
