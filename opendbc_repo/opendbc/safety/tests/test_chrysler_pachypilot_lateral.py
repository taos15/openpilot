#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common


class TestChryslerPachypilotLateralSafety(common.SafetyTestBase):
  DBC = "chrysler_pacifica_2017_hybrid_generated"
  SAFETY_MODEL = CarParams.SafetyModel.chrysler
  SAFETY_PARAM = 0x8

  def setUp(self):
    super().setUp()
    self.now = 1_000_000
    self.safety.set_timer(self.now)
    self.physical_counter = 0

  def _set_time(self, now):
    self.now = now
    self.safety.set_timer(now)

  def _pcm_msg(self, available=False, active=False, faulted=0):
    values = {"ACC_AVAILABLE": available, "ACC_ACTIVE": active, "ACC_FAULTED": faulted}
    return self.packer.make_can_msg_safety("DAS_3", 0, values)

  def _button_msg(self, cancel=False, resume=False, counter=None, **buttons):
    values = {"ACC_Cancel": cancel, "ACC_Resume": resume, **buttons}
    if counter is not None:
      values["COUNTER"] = counter
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", 0, values)

  def _physical(self, **buttons):
    msg = self._button_msg(counter=self.physical_counter, **buttons)
    self.physical_counter = (self.physical_counter + 1) % 16
    return self._rx(msg)

  def _speed_msg(self, speed_mps=17.543916):
    values = {"SPEED_LEFT": speed_mps, "SPEED_RIGHT": speed_mps}
    return self.packer.make_can_msg_safety("SPEED_1", 0, values)

  def _eps_msg(self, torque=0):
    values = {"EPS_TORQUE_MOTOR": torque}
    return self.packer.make_can_msg_safety("EPS_2", 0, values)

  def _brake_msg(self, brake=False):
    values = {"Brake_Pedal_State": 1 if brake else 0}
    return self.packer.make_can_msg_safety("ESP_1", 0, values)

  def _gas_msg(self, gas=0):
    values = {"Accelerator_Position": gas}
    return self.packer.make_can_msg_safety("ECM_5", 0, values)

  def _torque_msg(self, torque=1, steer_req=1):
    values = {"STEERING_TORQUE": torque, "LKAS_CONTROL_BIT": steer_req}
    return self.packer.make_can_msg_safety("LKAS_COMMAND", 0, values)

  def _demand(self, demand=True):
    self.safety.safety_pachypilot_lateral_heartbeat(demand)

  def _allowed(self):
    return self.safety.safety_pachypilot_lateral_allowed()

  def _refresh_motion_and_pedal(self, speed_mps=17.543916, refresh_brake=True):
    for _ in range(6):
      self._rx(self._speed_msg(speed_mps))
      self._rx(self._eps_msg())
    if refresh_brake:
      self._rx(self._brake_msg(False))
    self._rx(self._gas_msg())

  def _prime(self, *, demand=True, speed_mps=17.543916, speed=True, eps=True):
    self._demand(demand)
    self._rx(self._pcm_msg(available=False))
    if speed or eps:
      for _ in range(6):
        if speed:
          self._rx(self._speed_msg(speed_mps))
        if eps:
          self._rx(self._eps_msg())
    self._rx(self._brake_msg(False))
    self._rx(self._gas_msg())
    self._physical()  # establish an unpressed baseline; first Main sample is not an edge
    self._physical(ACC_OnOff=True)
    self._physical()
    self._rx(self._pcm_msg(available=True))

  def _restart_sequence(self):
    self._rx(self._pcm_msg(available=False))
    self._physical(ACC_OnOff=True)
    self._physical()
    self._rx(self._pcm_msg(available=True))

  def test_physical_sequence_and_preauthorization_are_required(self):
    self.assertFalse(self._allowed())
    self._prime()
    self.assertTrue(self._allowed())
    self.assertFalse(self.safety.get_controls_allowed())  # observer sequence never assigns stock controls
    self.assertTrue(self._tx(self._torque_msg()))

  def test_demand_alone_and_late_demand_cannot_arm(self):
    self._demand(True)
    self.assertFalse(self._allowed())

    self._prime(demand=False)
    self.assertFalse(self._allowed())
    self._demand(True)
    self._rx(self._pcm_msg(available=False))
    self._rx(self._pcm_msg(available=True))
    self.assertFalse(self._allowed())
    self.assertFalse(self._tx(self._torque_msg()))

  def test_first_main_sample_and_loopback_are_not_rising_edges(self):
    for loopback_flag in (None, "returned", "rejected"):
      with self.subTest(loopback_flag=loopback_flag):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self.physical_counter = 0
        self._demand(True)
        self._rx(self._pcm_msg(available=False))
        self._refresh_motion_and_pedal()
        if loopback_flag is None:
          self._physical(ACC_OnOff=True)  # no prior physical sample
        else:
          msg = self._button_msg(counter=0, ACC_OnOff=True)
          setattr(msg[0], loopback_flag, 1)
          self._rx(msg)
        self._rx(self._pcm_msg(available=True))
        self.assertFalse(self._allowed())

  def test_acc_active_and_standby_use_only_independent_permission(self):
    self._prime()
    self.assertTrue(self._allowed())
    self._rx(self._pcm_msg(available=True, active=True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._torque_msg()))

    self._demand(False)
    self.assertFalse(self._allowed())
    self.safety.set_controls_allowed(True)  # stock state is deliberately not a fallback
    self.assertFalse(self._tx(self._torque_msg()))
    self.assertTrue(self._tx(self._torque_msg(torque=0, steer_req=0)))
    self._demand(True)
    self.assertFalse(self._allowed())

  def test_brake_cancel_main_off_and_fault_revoke_before_tx(self):
    for event in ("brake", "cancel", "main_button_off", "cruise_main_off", "available_off", "fault"):
      with self.subTest(event=event):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self.physical_counter = 0
        self._prime()
        self.assertTrue(self._allowed())
        if event == "brake":
          self._rx(self._brake_msg(True))
        elif event == "cancel":
          self._physical(ACC_Cancel=True)
        elif event == "main_button_off":
          self._physical(ACC_OnOff=True)
        elif event == "cruise_main_off":
          self._physical(Cruise_OnOff=True)
        elif event == "available_off":
          self._rx(self._pcm_msg(available=False))
        else:
          self._rx(self._pcm_msg(available=True, faulted=1))
        self.assertFalse(self._allowed())
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self._torque_msg()))

  def test_set_resume_and_ready_transitions_do_not_rearm(self):
    self._prime()
    self._physical(ACC_Cancel=True)
    self.assertFalse(self._allowed())
    self._physical()
    for button in ("ACC_Resume", "ACC_Decel"):
      self._physical(**{button: True})
      self._physical()
      self._rx(self._pcm_msg(available=False))
      self._rx(self._pcm_msg(available=True))
      self.safety.set_controls_allowed(True)
      self.assertFalse(self._allowed())
      self.assertFalse(self._tx(self._torque_msg()))

    # Only a new physical Main rising plus factory OFF->ready sequence can rearm.
    self._demand(True)
    self._rx(self._pcm_msg(available=False))
    self._refresh_motion_and_pedal()
    self._restart_sequence()
    self.assertTrue(self._allowed())

  def test_host_lease_expiry_revokes_and_new_demand_does_not_rearm(self):
    self._prime()
    self._set_time(self.now + 250_000)
    self._rx(self._pcm_msg(available=True))
    self._refresh_motion_and_pedal()
    self._physical()
    self.assertTrue(self._allowed())

    self._set_time(self.now + 1)
    self._rx(self._pcm_msg(available=True))
    self._refresh_motion_and_pedal()
    self._physical()
    self.assertFalse(self._allowed())
    self._demand(True)
    self.assertFalse(self._allowed())

  def test_every_required_input_has_bounded_age(self):
    for stale in ("available", "brake", "buttons", "speed", "eps"):
      with self.subTest(stale=stale):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self.physical_counter = 0
        self._prime()
        self._set_time(self.now + 100_001)
        self._demand(True)
        if stale != "available":
          self._rx(self._pcm_msg(available=True))
        if stale != "brake":
          self._rx(self._brake_msg(False))
        self._rx(self._gas_msg())
        if stale != "buttons":
          self._physical()
        if stale not in ("speed", "eps"):
          self._refresh_motion_and_pedal(refresh_brake=stale != "brake")
        elif stale == "speed":
          for _ in range(6):
            self._rx(self._eps_msg())
        else:
          for _ in range(6):
            self._rx(self._speed_msg())
        self.assertFalse(self._allowed())
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self._torque_msg()))

  def test_speed_floor_uses_measured_dbc_units(self):
    # Raw counts 53, 246 and 247 convert to these m/s values using the DBC's 0.071028 m/s factor.
    for speed_mps, expected in ((3.764484, False), (17.472888, False), (17.543916, True)):
      with self.subTest(speed_mps=speed_mps):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self.physical_counter = 0
        self._prime(speed_mps=speed_mps)
        # Low but fresh speed does not revoke MAIN readiness; it only denies torque authorization.
        self.assertTrue(self.safety.safety_a.state.chrysler_lateral_ready)
        self.assertEqual(expected, self._allowed())
        self.safety.set_controls_allowed(True)
        self.assertEqual(expected, self._tx(self._torque_msg()))

    self._reset_safety_hooks()
    self._set_time(1_000_000)
    self.physical_counter = 0
    self._prime(speed_mps=17.543916)
    for _ in range(6):
      self._rx(self._speed_msg(17.472888))
    self.assertFalse(self._allowed())
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._torque_msg()))

  def test_missing_speed_or_eps_measurement_fails_closed(self):
    for missing in ("speed", "eps"):
      with self.subTest(missing=missing):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self.physical_counter = 0
        self._prime(speed=missing != "speed", eps=missing != "eps")
        self.assertFalse(self._allowed())
        self.assertFalse(self._tx(self._torque_msg()))

  def test_stock_torque_limits_and_request_bit_are_retained(self):
    for torque in (3, 4):
      with self.subTest(torque=torque):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self.physical_counter = 0
        self._prime()
        self.safety.set_desired_torque_last(0)
        self.safety.set_rt_torque_last(0)
        self.safety.set_torque_meas(0, 0)
        self.assertEqual(torque <= 3, self._tx(self._torque_msg(torque=torque)))

    self._reset_safety_hooks()
    self._set_time(1_000_000)
    self.physical_counter = 0
    self._prime()
    self.safety.set_desired_torque_last(261)
    self.safety.set_rt_torque_last(261)
    self.safety.set_torque_meas(261, 261)
    self.assertTrue(self._tx(self._torque_msg(torque=261)))
    self.assertFalse(self._tx(self._torque_msg(torque=262)))
    self.assertFalse(self._tx(self._torque_msg(torque=1, steer_req=0)))

  def test_generic_rx_invalid_quarantine_and_physical_rearm(self):
    self._prime()
    bad = self._pcm_msg(available=True)
    bad[0].data[7] ^= 1
    self.assertFalse(self._rx(bad))
    self.assertFalse(self.safety.safety_a.state.chrysler_lateral_ready)
    self.assertFalse(self.safety.safety_b.state.chrysler_lateral_ready)
    self.assertFalse(self._allowed())
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._torque_msg()))

    # After 250 ms all required fresh frames have necessarily passed generic validation again.
    self._set_time(self.now + 250_000)
    self._demand(True)
    self._rx(self._pcm_msg(available=True))
    self._refresh_motion_and_pedal()
    self._physical()
    self.assertFalse(self._allowed())  # quarantine expires, but ready-level rearm remains forbidden
    self._set_time(self.now + 1)
    self._demand(True)
    self._restart_sequence()
    self.assertTrue(self._allowed())

  def test_generic_invalid_state_is_not_latched_in_stock_mode(self):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, 0)
    bad = self._pcm_msg(available=False)
    bad[0].data[7] ^= 1
    self.assertFalse(self._rx(bad))
    self.assertFalse(self.safety.safety_a.state.chrysler_lateral_rx_invalid_seen)
    self.assertFalse(self._allowed())

  def test_stock_cruise_button_rules_unchanged_without_cruise_flag(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._button_msg(cancel=True)))
      self.assertEqual(controls_allowed, self._tx(self._button_msg(resume=True)))
      self.assertFalse(self._tx(self._button_msg(ACC_Decel=True)))
      self.assertFalse(self._tx(self._button_msg(ACC_Accel=True)))
      self.assertFalse(self._tx(self._button_msg(cancel=True, resume=True)))

  def test_permission_redundant_disagreement_fails_closed(self):
    self._prime()
    self.safety.safety_b.state.chrysler_lateral_ready = False
    self.assertFalse(self._allowed())
    self.assertFalse(self.safety.safety_a.state.chrysler_lateral_ready)
    self.assertFalse(self.safety.safety_b.state.chrysler_lateral_ready)
    self.assertTrue(self.safety.safety_redundancy_fault)
    self.safety.safety_redundancy_fault = False

  def test_tx_redundant_disagreement_blocks_nonzero_torque(self):
    self._prime()
    self.safety.safety_b.state.chrysler_lateral_ready = False
    self.assertFalse(self._tx(self._torque_msg()))
    self.assertFalse(self.safety.safety_a.state.chrysler_lateral_ready)
    self.assertFalse(self.safety.safety_b.state.chrysler_lateral_ready)
    self.assertTrue(self.safety.safety_redundancy_fault)
    self.safety.safety_redundancy_fault = False

  def test_mode_guard_rejects_wrong_mode_and_platform(self):
    for mode, platform, flag in ((CarParams.SafetyModel.noOutput, 0, True),
                                 (self.SAFETY_MODEL, 1, True),
                                 (self.SAFETY_MODEL, 0, False)):
      with self.subTest(mode=mode, platform=platform, flag=flag):
        for copy in (self.safety.safety_a, self.safety.safety_b):
          copy.setup.current_safety_mode = mode
          copy.setup.chrysler_platform = platform
          copy.setup.chrysler_pachypilot_lateral = flag
        self._demand(True)
        self.assertFalse(self._allowed())

  def test_common_validity_guards_revoke_ready(self):
    for guard in ("rx_checks", "relay", "cancel"):
      with self.subTest(guard=guard):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self.physical_counter = 0
        self._prime()
        if guard == "rx_checks":
          self.safety.safety_a.state.safety_rx_checks_invalid = True
          self.safety.safety_b.state.safety_rx_checks_invalid = True
        elif guard == "relay":
          self.safety.set_relay_malfunction(True)
        else:
          self._physical(ACC_Cancel=True)
        self.assertFalse(self._allowed())
        self.assertFalse(self.safety.safety_a.state.chrysler_lateral_ready)

  def test_available_drop_with_valid_common_inputs_still_revokes(self):
    self._prime()
    self._rx(self._pcm_msg(available=False))
    # Model a corrupted ready latch independently of the normal DAS_3 revoke.
    self.safety.safety_a.state.chrysler_lateral_ready = True
    self.safety.safety_b.state.chrysler_lateral_ready = True
    self.assertFalse(self._allowed())
    self.assertFalse(self.safety.safety_a.state.chrysler_lateral_ready)

  def test_main_requires_previous_das_sample_and_held_main_is_not_an_edge(self):
    for with_das_sample in (False, True):
      with self.subTest(with_das_sample=with_das_sample):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self.physical_counter = 0
        self._demand(True)
        if with_das_sample:
          self._rx(self._pcm_msg(available=False))
        self._refresh_motion_and_pedal()
        self._physical()
        self._physical(ACC_OnOff=True)
        self._physical(ACC_OnOff=True)  # held Main: no second rising edge
        self._physical()
        self._rx(self._pcm_msg(available=True))
        self.assertEqual(with_das_sample, self._allowed())

  def test_pending_consent_requires_fresh_main_and_valid_inputs(self):
    for timeout in (False, True):
      with self.subTest(timeout=timeout):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self.physical_counter = 0
        self._demand(True)
        self._rx(self._pcm_msg(available=False))
        self._refresh_motion_and_pedal()
        self._physical()
        self._physical(ACC_OnOff=True)
        self._physical()
        if timeout:
          # Keep the host lease alive without supplying any more vehicle samples.
          self._set_time(self.now + 250_000)
          self._demand(True)
          self._set_time(self.now + 250_000)
          self._demand(True)
          self._set_time(self.now + 1)
          self._physical()  # expires pending consent before the factory ready edge
        else:
          # Main is still fresh, but all vehicle inputs are stale at the ready edge.
          self._set_time(self.now + 100_001)
        self._rx(self._pcm_msg(available=True))
        self.assertFalse(self._allowed())

  def test_expired_pending_consent_rejects_ready_edge(self):
    self._demand(True)
    self._rx(self._pcm_msg(available=False))
    self._refresh_motion_and_pedal()
    self._physical()
    self._physical(ACC_OnOff=True)
    self._physical()
    self._set_time(self.now + 250_000)
    self._demand(True)
    self._set_time(self.now + 250_000)
    self._demand(True)
    self._set_time(self.now + 1)
    self.assertTrue(self.safety.safety_a.state.chrysler_lateral_main_pending)
    self._rx(self._pcm_msg(available=True))
    self.assertFalse(self.safety.safety_a.state.chrysler_lateral_ready)
    self.assertFalse(self._allowed())

  def test_tx_detects_backup_only_lateral_mode_flag(self):
    self.safety.safety_a.setup.chrysler_pachypilot_lateral = False
    self.safety.safety_b.setup.chrysler_pachypilot_lateral = True
    try:
      self.assertTrue(self._tx(self._button_msg(cancel=True)))
      self.safety.safety_a.setup.current_safety_mode = CarParams.SafetyModel.noOutput
      self.safety.safety_b.setup.current_safety_mode = CarParams.SafetyModel.noOutput
      self.assertTrue(self._tx(self._button_msg(cancel=True)))
    finally:
      self.safety.safety_a.setup.current_safety_mode = self.SAFETY_MODEL
      self.safety.safety_b.setup.current_safety_mode = self.SAFETY_MODEL
      self.safety.safety_b.setup.chrysler_pachypilot_lateral = False

  def test_flag_off_and_alternate_platforms_have_no_independent_permission(self):
    for param in (0, 1 | self.SAFETY_PARAM, 2 | self.SAFETY_PARAM):
      with self.subTest(param=param):
        self.safety.set_safety_hooks(self.SAFETY_MODEL, param)
        self._demand(True)
        self.assertFalse(self._allowed())
        self.assertFalse(self.safety.safety_a.setup.chrysler_pachypilot_lateral)


if __name__ == "__main__":
  unittest.main()
