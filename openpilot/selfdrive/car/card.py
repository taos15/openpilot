#!/usr/bin/env python3
import os
import time
import threading
from dataclasses import replace

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log
from opendbc.car.structs import car

from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from openpilot.pachypilot.cruise.driver_session import FRESHNESS_NS
from openpilot.pachypilot.cruise.live import LiveCruise, has_pacifica_activation_evidence, supports_pacifica_features
from openpilot.pachypilot.cruise.settings import AUTO_FOLLOW_PARAM, CURVE_PARAM, ECO_PARAM, STOCK_ACC_TEST_PARAM, CruiseSettings
from openpilot.pachypilot.lateral import apply_jve_lateral_tune
from openpilot.pachypilot.lateral_authority import LATERAL_SAFETY_FLAG, LATERAL_TEST_PARAM, message_fresh
from openpilot.pachypilot.vehicle_selection import get_selected_vehicle
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.cruise import VCruiseHelper

REPLAY = "REPLAY" in os.environ

EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams

  def __init__(self, CI=None, RI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents'])
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'radarTracks'])

    self.can_rcv_cum_timeout_counter = 0
    self.latest_can_observation_ns = 0
    self.pachypilot_can_received = False

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()
    stock_acc_test = self.params.get_bool(STOCK_ACC_TEST_PARAM)
    lateral_test = self.params.get_bool(LATERAL_TEST_PARAM)

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = self.params.get_bool("IsReleaseBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      # Experimental actuator capability requires this ignition's FW, not a prior vehicle's cache.
      if cached_params_raw is not None and not (stock_acc_test or lateral_test):
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      selected_vehicle = get_selected_vehicle(self.params, interfaces.keys())
      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, cached_params,
                        selected_vehicle=selected_vehicle)
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP)
      self.CP = self.CI.CP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      assert RI is not None
      self.CI, self.CP = CI, CI.CP
      self.RI = RI

    self.CP.alternativeExperience = 0
    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]

    self.pachypilot_lateral_test = False
    self.pachypilot_cruise = None
    pacifica_controls_verified = supports_pacifica_features(self.CP) and has_pacifica_activation_evidence(self.CP)
    if pacifica_controls_verified:
      apply_jve_lateral_tune(self.CP)
    if not REPLAY and CI is None and (stock_acc_test or lateral_test) and pacifica_controls_verified:
      self.configure_pachypilot_safety(stock_acc_test, lateral_test)

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp, block=True)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes, block=True)
    self.params.put("CarParamsCache", cp_bytes)
    self.params.put("CarParamsPersistent", cp_bytes)

    self.v_cruise_helper = VCruiseHelper(self.CP)

    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

  def state_update(self) -> tuple[car.CarState, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    can_list = can_capnp_to_list(can_strs)
    # CAN envelopes are published by pandad with CLOCK_BOOTTIME, while Python
    # control envelopes use CLOCK_MONOTONIC. Keep the two time domains separate.
    self.pachypilot_can_received = bool(can_list)
    if can_list:
      self.latest_can_observation_ns = can_list[-1][0]

    # Update carState from CAN
    CS = self.CI.update(can_list)

    # Update radar tracks from CAN
    RD: structs.RadarDataT | None = self.RI.update(can_list)

    self.sm.update(0)

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)

    return CS, RD

  def state_publish(self, CS: car.CarState, RD: structs.RadarDataT | None):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    if RD is not None:
      tracks_msg = messaging.new_message('radarTracks')
      # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
      tracks_msg.valid = not RD.errors.canError
      tracks_msg.radarTracks = RD
      self.pm.send('radarTracks', tracks_msg)

  def controls_update(self, CS: car.CarState, CC: car.CarControl):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool("ControlsReady", True)

    if self.sm.all_alive(['carControl']):
      # send car controls over can
      now_nanos = self.can_log_mono_time if REPLAY else time.monotonic_ns()
      can_now_nanos = self.pachypilot_can_clock_ns() if self.pachypilot_cruise is not None or self.pachypilot_lateral_test else now_nanos
      if self.pachypilot_lateral_test and CC.latActive and not self.pachypilot_lateral_command_valid(CS, now_nanos, can_now_nanos):
        CC = CC.as_builder()
        CC.latActive = False
        CC.actuators.torque = 0.0
      if self.pachypilot_cruise is not None:
        self.update_pachypilot_cruise(CS, CC, now_nanos, can_now_nanos)
      control_nanos = can_now_nanos if self.pachypilot_cruise is not None else now_nanos
      self.last_actuators_output, can_sends = self.CI.apply(CC, control_nanos)
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))

      self.CC_prev = CC
    elif self.pachypilot_cruise is not None:
      self.pachypilot_cruise.reset()

  def configure_pachypilot_safety(self, stock_acc_test: bool, lateral_test: bool):
    from opendbc.car.chrysler.carcontroller import CarController as ChryslerController
    from opendbc.car.chrysler.carstate import CarState as ChryslerState
    from opendbc.car.chrysler.values import ChryslerSafetyFlags

    if len(self.CP.safetyConfigs) != 1 or self.CP.safetyConfigs[0].safetyModel != car.CarParams.SafetyModel.chrysler:
      return
    self.pachypilot_lateral_test = lateral_test
    if self.pachypilot_lateral_test:
      self.CP.safetyConfigs[0].safetyParam |= LATERAL_SAFETY_FLAG
    if not stock_acc_test or not isinstance(self.CI.CS, ChryslerState) or not isinstance(self.CI.CC, ChryslerController):
      if self.pachypilot_lateral_test:
        self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents', 'selfdriveState'])
      return
    self.pachypilot_acc_state = self.CI.CS
    self.pachypilot_acc_controller = self.CI.CC
    self.pachypilot_cruise_settings = self.read_pachypilot_cruise_settings()
    self.pachypilot_cruise = LiveCruise(self.pachypilot_cruise_settings)
    self.CP.safetyConfigs[0].safetyParam |= ChryslerSafetyFlags.PACHYPILOT_ACC.value
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents', 'selfdriveState', 'driverMonitoringState',
                                  'longitudinalPlan', 'controlsState', 'modelV2', 'radarState'])

  def pachypilot_lateral_command_valid(self, CS: car.CarState, now_nanos: int, can_now_nanos: int) -> bool:
    return (CS.canValid and self.pachypilot_can_received and self.pachypilot_can_fresh(can_now_nanos)
            and not (CS.canTimeout or CS.brakePressed or CS.regenBraking or CS.accFaulted
                                or CS.steerFaultTemporary or CS.steerFaultPermanent)
            and CS.cruiseState.available and not CS.cruiseState.nonAdaptive
            and CS.vEgo > max(self.CP.minSteerSpeed, 0.3) and not CS.standstill
            and message_fresh(self.sm, 'carControl', now_nanos)
            and message_fresh(self.sm, 'selfdriveState', now_nanos)
            and self.sm['selfdriveState'].pachypilotLateralAuthorized)

  @staticmethod
  def pachypilot_can_clock_ns() -> int:
    return time.clock_gettime_ns(getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC))

  def pachypilot_can_fresh(self, can_now_nanos: int) -> bool:
    return self.latest_can_observation_ns > 0 and 0 <= can_now_nanos - self.latest_can_observation_ns <= FRESHNESS_NS

  def pachypilot_message_fresh(self, service: str, now_nanos: int, max_age_ns: int = FRESHNESS_NS) -> bool:
    if service == 'onroadEvents':
      # This stream is intentionally event-driven in addition to nominal 1 Hz logging.
      stamp = self.sm.logMonoTime[service]
      return self.sm.valid[service] and self.sm.seen[service] and stamp > 0 and 0 <= now_nanos - stamp <= max_age_ns
    return message_fresh(self.sm, service, now_nanos, max_age_ns)

  def read_pachypilot_cruise_settings(self) -> CruiseSettings:
    return CruiseSettings(
      metric=self.params.get_bool("IsMetric"),
      eco_level=self.params.get(ECO_PARAM, return_default=True),
      auto_follow=self.params.get(AUTO_FOLLOW_PARAM, return_default=True),
      slow_in_curves=self.params.get(CURVE_PARAM, return_default=True),
    )

  def update_pachypilot_cruise(self, CS: car.CarState, CC: car.CarControl, now_nanos: int, can_now_nanos: int):
    assert self.pachypilot_cruise is not None

    def fresh(service, max_age_ns=FRESHNESS_NS):
      return self.pachypilot_message_fresh(service, now_nanos, max_age_ns)

    dm = self.sm['driverMonitoringState']
    controls_state = self.sm['controlsState']
    panda_states = self.sm['pandaStates']
    safety_ok = self.pachypilot_message_fresh('pandaStates', can_now_nanos) and len(panda_states) == 1 and all(
      ps.controlsAllowed and not (ps.safetyRxChecksInvalid or ps.heartbeatLost or ps.faults)
      and ps.faultStatus == log.PandaState.FaultStatus.none
      and ps.safetyModel == self.CP.safetyConfigs[0].safetyModel
      and ps.safetyParam == self.CP.safetyConfigs[0].safetyParam
      and ps.alternativeExperience == self.CP.alternativeExperience for ps in panda_states
    )
    # Events are sent on change and once per second; other authorizations still require subsecond updates.
    app_active = (fresh('carControl') and fresh('selfdriveState') and fresh('onroadEvents', 1_250_000_000)
                  and CC.enabled and self.sm['selfdriveState'].active and self.sm['selfdriveState'].enabled
                  and not any(e.userDisable or e.immediateDisable or e.softDisable for e in self.sm['onroadEvents']))
    policy_services = ['longitudinalPlan', 'controlsState', 'modelV2', 'radarState']
    plan = self.sm['longitudinalPlan']
    probs = self.sm['modelV2'].meta.disengagePredictions.gasPressProbs
    policy_at_ns = -FRESHNESS_NS - 1
    radar = self.sm['radarState']
    errors = radar.radarErrors
    radar_ok = not (errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary)
    if all(fresh(s) for s in policy_services) and radar_ok and 0 < plan.modelMonoTime <= now_nanos and 0 < radar.mdMonoTime <= now_nanos:
      policy_at_ns = min(plan.modelMonoTime, radar.mdMonoTime, *(self.sm.logMonoTime[s] for s in policy_services))
    settings = self.pachypilot_cruise_settings
    self.pachypilot_cruise.configure(settings)
    readback = self.pachypilot_acc_state.pachypilot_acc_readback() if self.pachypilot_can_fresh(can_now_nanos) else None
    if readback is not None:
      readback = replace(readback, observed_at_ns=readback.observed_at_ns + now_nanos - can_now_nanos)
    targets = self.pachypilot_cruise.update(
      cs=CS, readback=readback, now_ns=now_nanos, policy_at_ns=policy_at_ns,
      speeds=plan.speeds, accels=plan.accels, throttle_probability=probs[1] if len(probs) > 1 else -1.0,
      desired_curvature=controls_state.desiredCurvature, app_active=app_active, safety_ok=safety_ok,
      driver_monitor_ok=(fresh('driverMonitoringState') and not (dm.lockout or dm.alwaysOnLockout or dm.noResponseForceDecel)
                         and dm.alertLevel == log.DriverMonitoringState.AlertLevel.none),
      stock_request=(not self.pachypilot_can_received or CC.cruiseControl.cancel or CC.cruiseControl.resume
                     or controls_state.forceDecel or plan.fcw or plan.shouldStop),
    )
    self.pachypilot_acc_controller.set_pachypilot_cruise_targets(speed_mps=targets.speed_mps, gap_bars=targets.gap_bars, is_metric=settings.metric)

  def step(self):
    CS, RD = self.state_update()

    self.state_publish(CS, RD)

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'])

    self.initialized_prev = initialized
    self.CS_prev = CS

  def params_thread(self, evt):
    while not evt.is_set():
      self.is_metric = self.params.get_bool("IsMetric")
      self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)
      if self.pachypilot_cruise is not None:
        self.pachypilot_cruise_settings = self.read_pachypilot_cruise_settings()
      time.sleep(0.1)

  def card_thread(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
