import unittest

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.pachypilot.lateral_authority import (
  HOST_FRESHNESS_NS,
  LATERAL_SAFETY_FLAG,
  LateralAuthority,
  consumer_data_fresh,
  is_lateral_test_mode,
)

ButtonType = car.CarState.ButtonEvent.Type
GearShifter = car.CarState.GearShifter


class FakeSubMaster:
  def __init__(self, messages, now_ns):
    self.messages = messages
    self.logMonoTime = dict.fromkeys(messages, now_ns)
    self.seen = dict.fromkeys(messages, True)
    self.valid = dict.fromkeys(messages, True)
    self.alive = dict.fromkeys(messages, True)
    self.freq_ok = dict.fromkeys(messages, True)
    self.checks = True

  def __getitem__(self, service):
    return self.messages[service]

  def all_checks(self):
    return self.checks

  def advance(self, now_ns):
    for service in self.logMonoTime:
      self.logMonoTime[service] = now_ns


class TestLateralAuthority(unittest.TestCase):
  def setUp(self):
    self.cp = car.CarParams.new_message()
    self.cp.carFingerprint = "CHRYSLER_PACIFICA_2019_HYBRID"
    self.cp.safetyConfigs = [{"safetyModel": car.CarParams.SafetyModel.chrysler, "safetyParam": LATERAL_SAFETY_FLAG}]

    self.cs = car.CarState.new_message()
    self.cs.canValid = True
    self.cs.gearShifter = GearShifter.drive
    self.cs.cruiseState.available = True

    self.panda = log.PandaState.new_message()
    self.panda.safetyModel = car.CarParams.SafetyModel.chrysler
    self.panda.safetyParam = LATERAL_SAFETY_FLAG

    device_motion = log.DeviceMotion.new_message()
    device_motion.posenetOK = True
    device_motion.inputsOK = True
    extrinsics = log.ExtrinsicsCalibration.new_message()
    extrinsics.calStatus = log.ExtrinsicsCalibration.Status.calibrated
    vehicle_params = log.VehicleParameters.new_message()
    vehicle_params.valid = True

    self.now_ns = 1_000_000_000
    self.sm = FakeSubMaster({
      "deviceMotion": device_motion,
      "modelV2": log.ModelDataV2.new_message(),
      "driverMonitoringState": log.DriverMonitoringState.new_message(),
      "pandaStates": [self.panda],
      "extrinsicsCalibration": extrinsics,
      "vehicleParameters": vehicle_params,
      "selfdriveState": log.SelfdriveState.new_message(),
      "carState": self.cs,
    }, self.now_ns)
    self.authority = LateralAuthority(self.cp)

  def tick(self, *, allowed=False, events_blocked=False, lateral_override=False, observed_at_ns=None,
           car_state_available=True, stale_services=(), initialized=True, pose=True, panda_now_ns=None):
    self.now_ns += 10_000_000
    self.sm.advance(self.now_ns)
    panda_now_ns = self.now_ns if panda_now_ns is None else panda_now_ns
    self.sm.logMonoTime["pandaStates"] = panda_now_ns
    for service in stale_services:
      self.sm.logMonoTime[service] = self.now_ns - HOST_FRESHNESS_NS - 1
    self.panda.pachypilotLateralAllowed = allowed
    return self.authority.update(
      now_ns=self.now_ns,
      now_panda_ns=panda_now_ns,
      cs=self.cs,
      car_state_observed_at_ns=(self.now_ns if car_state_available else None) if observed_at_ns is None else observed_at_ns,
      sm=self.sm,
      initialized=initialized,
      calibrated_pose=object() if pose else None,
      events_blocked=events_blocked,
      lateral_override=lateral_override,
    )

  def arm(self, *, enabled=False):
    self.cs.cruiseState.enabled = enabled
    state = self.tick(allowed=False)
    self.assertTrue(state.demand)
    self.assertFalse(state.authorized)
    state = self.tick(allowed=True)
    self.assertTrue(state.demand)
    self.assertTrue(state.authorized)
    return state

  def test_ready_standby_requires_firmware_grant(self):
    self.arm(enabled=False)
    self.assertTrue(self.cs.cruiseState.available)
    self.assertFalse(self.cs.cruiseState.enabled)

  def test_active_path_requires_stock_ready_and_active_consistency(self):
    self.arm(enabled=True)
    self.cs.cruiseState.available = False
    state = self.tick(allowed=True)
    self.assertFalse(state.authorized)

  def test_demand_precedes_acc_main_press_while_stock_is_off(self):
    self.cs.cruiseState.available = False
    state = self.tick(allowed=False)
    self.assertTrue(state.demand)
    self.assertFalse(state.authorized)

    self.cs.cruiseState.available = True
    state = self.tick(allowed=True)
    self.assertTrue(state.authorized)

  def test_panda_boottime_clock_is_independent_of_monotonic_host_time(self):
    panda_now_ns = self.now_ns + 10_000_000_000
    state = self.tick(allowed=False, panda_now_ns=panda_now_ns)
    self.assertTrue(state.demand)
    state = self.tick(allowed=True, panda_now_ns=panda_now_ns + 10_000_000)
    self.assertTrue(state.authorized)

  def test_acc_off_on_requires_observed_firmware_revocation_and_new_grant(self):
    self.arm()
    self.cs.cruiseState.available = False
    state = self.tick(allowed=True)
    self.assertFalse(state.demand)
    self.assertFalse(state.authorized)

    # Demand returns for pre-arm, but a retained allowed=True cannot re-arm it.
    state = self.tick(allowed=True)
    self.assertTrue(state.demand)
    self.assertFalse(state.authorized)
    self.tick(allowed=False)
    self.cs.cruiseState.available = True
    self.assertTrue(self.tick(allowed=True).authorized)

  def test_non_adaptive_mode_is_not_hidden_by_acc_off_event_filtering(self):
    self.cs.cruiseState.available = False
    self.cs.cruiseState.nonAdaptive = True
    state = self.tick(allowed=False)
    self.assertFalse(state.demand)
    self.assertFalse(state.authorized)

  def test_missing_and_stale_driver_monitoring_block_demand(self):
    self.sm.seen["driverMonitoringState"] = False
    self.assertFalse(self.tick(allowed=False).demand)
    self.sm.seen["driverMonitoringState"] = True
    self.assertTrue(self.tick(allowed=False).demand)

    self.assertFalse(self.tick(allowed=True, stale_services=("driverMonitoringState",)).demand)

  def test_missing_stale_and_faulted_panda_health_block_and_clear_latch(self):
    self.arm()
    self.sm.seen["pandaStates"] = False
    state = self.tick(allowed=True)
    self.assertFalse(state.demand)
    self.assertFalse(state.authorized)

    self.sm.seen["pandaStates"] = True
    state = self.tick(allowed=True)
    self.assertTrue(state.demand)
    self.assertFalse(state.authorized)

    self.assertFalse(self.tick(allowed=True, stale_services=("pandaStates",)).demand)

    self.panda.heartbeatLost = True
    state = self.tick(allowed=True)
    self.assertFalse(state.demand)
    self.assertFalse(state.authorized)

  def test_brake_revokes_and_host_recovery_does_not_rearm(self):
    self.arm()
    self.cs.brakePressed = True
    state = self.tick(allowed=True)
    self.assertFalse(state.demand)
    self.assertFalse(state.authorized)

    self.cs.brakePressed = False
    state = self.tick(allowed=True)
    self.assertTrue(state.demand)
    self.assertFalse(state.authorized)
    self.tick(allowed=False)
    self.assertTrue(self.tick(allowed=True).authorized)

  def test_cancel_and_active_falling_edge_revoke_immediately(self):
    self.arm(enabled=True)
    self.cs.buttonEvents = [{"type": ButtonType.cancel, "pressed": True}]
    state = self.tick(allowed=True)
    self.assertFalse(state.demand)
    self.assertFalse(state.authorized)

    self.cs.buttonEvents = []
    self.cs.cruiseState.enabled = False
    state = self.tick(allowed=True)
    self.assertFalse(state.demand)
    self.assertFalse(state.authorized)

  def test_no_rearm_from_host_only_demand_after_fault(self):
    self.arm()
    self.sm.valid["driverMonitoringState"] = False
    self.assertFalse(self.tick(allowed=True).demand)
    self.sm.valid["driverMonitoringState"] = True
    state = self.tick(allowed=True)
    self.assertTrue(state.demand)
    self.assertFalse(state.authorized)
    self.tick(allowed=False)
    self.assertTrue(self.tick(allowed=True).authorized)

  def test_other_blocking_events_are_not_filtered(self):
    state = self.tick(allowed=False, events_blocked=True)
    self.assertFalse(state.demand)

  def test_actual_fresh_car_state_is_required(self):
    state = self.tick(allowed=False, car_state_available=False)
    self.assertFalse(state.demand)
    state = self.tick(allowed=False, observed_at_ns=self.now_ns - HOST_FRESHNESS_NS - 1)
    self.assertFalse(state.demand)
    self.cs.canValid = False
    self.assertFalse(self.tick(allowed=False).demand)

  def test_panda_configuration_must_match_exactly(self):
    self.tick(allowed=False)
    for attr, value in (("safetyModel", car.CarParams.SafetyModel.noOutput), ("safetyParam", 0), ("alternativeExperience", 1)):
      with self.subTest(attr=attr):
        previous = getattr(self.panda, attr)
        setattr(self.panda, attr, value)
        self.assertFalse(self.tick(allowed=True).authorized)
        setattr(self.panda, attr, previous)
        self.tick(allowed=False)

  def test_stock_fallback_is_blocked_when_mode_or_consumer_data_is_not_valid(self):
    self.cp.safetyConfigs[0].safetyParam = 0
    self.assertFalse(is_lateral_test_mode(self.cp))
    state = self.tick(allowed=True)
    self.assertFalse(state.demand)
    self.assertFalse(state.authorized)

    self.cp.safetyConfigs[0].safetyParam = LATERAL_SAFETY_FLAG
    self.assertTrue(consumer_data_fresh(self.sm, self.now_ns))
    self.sm.logMonoTime["selfdriveState"] = self.now_ns - HOST_FRESHNESS_NS - 1
    self.assertFalse(consumer_data_fresh(self.sm, self.now_ns))
    self.sm.logMonoTime["selfdriveState"] = self.now_ns
    self.sm.valid["carState"] = False
    self.assertFalse(consumer_data_fresh(self.sm, self.now_ns))


if __name__ == "__main__":
  unittest.main()
