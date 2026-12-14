"""Host fitness and firmware permission for the opt-in independent lateral test."""

import math
from dataclasses import dataclass

from openpilot.cereal import log
from opendbc.car.structs import car

LATERAL_TEST_PARAM = "PachyPilotLateralTest"
LATERAL_SAFETY_FLAG = 0x8
HOST_FRESHNESS_NS = 250_000_000

_AlertLevel = log.DriverMonitoringState.AlertLevel
_GearShifter = car.CarState.GearShifter
_ButtonType = car.CarState.ButtonEvent.Type
_SafetyModel = car.CarParams.SafetyModel

_CRITICAL_SERVICES = ("deviceMotion", "modelV2", "driverMonitoringState")
_CONSUMER_SERVICES = ("selfdriveState", "carState", "modelV2", "deviceMotion", "driverMonitoringState", "vehicleParameters")


def is_lateral_test_mode(cp: car.CarParams) -> bool:
  """The exact safety configuration selected by card; never infer it from demand."""
  return bool(
    not cp.passive and not cp.notCar and not cp.dashcamOnly
    and len(cp.safetyConfigs) == 1
    and cp.safetyConfigs[0].safetyModel == _SafetyModel.chrysler
    and cp.safetyConfigs[0].safetyParam & LATERAL_SAFETY_FLAG
  )


def message_fresh(sm, service: str, now_ns: int, max_age_ns: int = HOST_FRESHNESS_NS) -> bool:
  observed_at_ns = sm.logMonoTime[service]
  return bool(
    sm.seen[service] and sm.valid[service] and sm.alive[service] and sm.freq_ok[service]
    and 0 <= now_ns - observed_at_ns <= max_age_ns
  )


def consumer_data_fresh(sm, now_ns: int) -> bool:
  """Independent final-consumer gate for data used to produce lateral torque."""
  return all(message_fresh(sm, service, now_ns) for service in _CONSUMER_SERVICES)


def _panda_permission(sm, cp: car.CarParams, now_panda_ns: int) -> tuple[bool, bool]:
  # C++ MessageBuilder timestamps pandaStates with CLOCK_BOOTTIME, unlike the
  # Python producers compared with now_ns elsewhere in this module.
  if not message_fresh(sm, "pandaStates", now_panda_ns) or len(sm["pandaStates"]) != 1:
    return False, False

  panda = sm["pandaStates"][0]
  config = cp.safetyConfigs[0]
  healthy = bool(
    panda.safetyModel == config.safetyModel
    and panda.safetyParam == config.safetyParam
    and panda.alternativeExperience == cp.alternativeExperience
    and panda.faultStatus == log.PandaState.FaultStatus.none
    and not (panda.faults or panda.heartbeatLost or panda.safetyRxChecksInvalid)
  )
  return healthy, healthy and bool(panda.pachypilotLateralAllowed)


def _factory_state_fit(cs: car.CarState) -> bool:
  return bool(
    cs.canValid and not cs.canTimeout
    and cs.gearShifter in (_GearShifter.drive, _GearShifter.low)
    and not (
      cs.gasPressed or cs.brakePressed or cs.regenBraking or cs.parkingBrake
      or cs.steerFaultTemporary or cs.steerFaultPermanent or cs.steeringDisengage
      or cs.accFaulted or cs.carNotReady or cs.vehicleSensorsInvalid or cs.invalidLkasSetting
      or cs.espDisabled or cs.espActive or cs.cruiseState.nonAdaptive
    )
  )


@dataclass(frozen=True)
class LateralAuthorityState:
  demand: bool = False
  authorized: bool = False


class LateralAuthority:
  """Demand continuous fitness, but latch only a fresh firmware-granted permission."""

  def __init__(self, cp: car.CarParams):
    self.CP = cp
    self._stock_active: bool | None = None
    self._stock_available: bool | None = None
    self._ready_for_permission = False
    self._permission_latched = False
    self.state = LateralAuthorityState()

  def reset(self) -> None:
    self._stock_active = None
    self._stock_available = None
    self._ready_for_permission = False
    self._permission_latched = False
    self.state = LateralAuthorityState()

  def update(
    self, *, now_ns: int, now_panda_ns: int, cs: car.CarState, car_state_observed_at_ns: int | None,
    sm, initialized: bool, calibrated_pose, events_blocked: bool, lateral_override: bool,
  ) -> LateralAuthorityState:
    if not is_lateral_test_mode(self.CP):
      self.reset()
      return self.state

    car_state_fresh = bool(
      car_state_observed_at_ns is not None
      and 0 <= now_ns - car_state_observed_at_ns <= HOST_FRESHNESS_NS
      and cs.canValid and not cs.canTimeout
    )

    stock_active = bool(cs.cruiseState.enabled)
    stock_available = bool(cs.cruiseState.available)
    stock_revoked = bool(
      (self._stock_active is True and not stock_active)
      or (self._stock_available is True and not stock_available)
      or any(button.type == _ButtonType.cancel for button in cs.buttonEvents)
    )
    if car_state_fresh:
      self._stock_active = stock_active
      self._stock_available = stock_available
    else:
      self._stock_active = None
      self._stock_available = None

    panda_healthy, firmware_allowed = _panda_permission(sm, self.CP, now_panda_ns)
    critical_fresh = all(message_fresh(sm, service, now_ns) for service in _CRITICAL_SERVICES)
    device_motion = sm["deviceMotion"]
    driver_monitor = sm["driverMonitoringState"]
    model = sm["modelV2"]
    pose_fit = bool(
      calibrated_pose is not None
      and device_motion.posenetOK and device_motion.inputsOK
      and sm.seen["extrinsicsCalibration"] and sm.valid["extrinsicsCalibration"]
      and sm["extrinsicsCalibration"].calStatus == log.ExtrinsicsCalibration.Status.calibrated
      and sm.seen["vehicleParameters"] and sm.valid["vehicleParameters"] and sm["vehicleParameters"].valid
    )
    driver_monitor_fit = bool(
      not (driver_monitor.lockout or driver_monitor.alwaysOnLockout or driver_monitor.noResponseForceDecel)
      and driver_monitor.alertLevel == _AlertLevel.none
    )
    model_fit = math.isfinite(model.action.desiredCurvature)

    demand = bool(
      initialized and car_state_fresh and critical_fresh and panda_healthy and sm.all_checks()
      and pose_fit and driver_monitor_fit and model_fit and _factory_state_fit(cs)
      and not stock_revoked and not events_blocked
    )

    can_track_permission = demand and panda_healthy and not stock_revoked
    stock_ready = bool(cs.cruiseState.available and not cs.cruiseState.nonAdaptive and not cs.accFaulted)
    if not can_track_permission:
      self._ready_for_permission = False
      self._permission_latched = False
    elif not firmware_allowed:
      self._permission_latched = False
      self._ready_for_permission = True
    elif not stock_ready:
      self._ready_for_permission = False
      self._permission_latched = False
    elif self._ready_for_permission:
      # A previously observed, healthy firmware revocation is mandatory. Neither
      # host demand nor an already-true/stale firmware indication can re-arm it.
      self._permission_latched = True
      self._ready_for_permission = False

    authorized = bool(
      can_track_permission and self._permission_latched and firmware_allowed and stock_ready and not lateral_override
    )
    self.state = LateralAuthorityState(demand=demand, authorized=authorized)
    return self.state
