#!/usr/bin/env python3
import itertools
import unittest

from opendbc.car.chrysler.values import ChryslerSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_chrysler import TestChryslerSafety


class TestChryslerAccSpeedGapSafety(TestChryslerSafety):
  """Opt-in factory-ACC set-speed/gap buttons; factory ACC retains brake/throttle."""

  SAFETY_PARAM = 0x4
  ACTIONS = ("ACC_Distance_Dec", "ACC_Accel", "ACC_Decel", "ACC_Distance_Inc")
  # Same safety mode and TX whitelist as TestChryslerSafety, not a foreign mode for the generic cross-mode scan.
  TX_MSGS = None

  def setUp(self):
    super().setUp()
    self.now = 1_000_000
    self.safety.set_timer(self.now)

  def test_tx_hook_on_wrong_safety_mode(self):
    # This variant intentionally shares the base mode's TX whitelist; hide that duplicate only during the scan.
    stock_tx_msgs = TestChryslerSafety.TX_MSGS
    TestChryslerSafety.TX_MSGS = None
    try:
      super().test_tx_hook_on_wrong_safety_mode()
    finally:
      TestChryslerSafety.TX_MSGS = stock_tx_msgs

  def test_tx_msg_in_scanned_range(self):
    for msg in TestChryslerSafety.TX_MSGS:
      self.assertIn(msg[0], self.SCANNED_ADDRS)

  def test_spam_can_buses(self):
    tx_msgs = {(addr, bus) for addr, bus in TestChryslerSafety.TX_MSGS}
    for bus in range(4):
      for addr in self.SCANNED_ADDRS:
        if (addr, bus) not in tx_msgs:
          self.assertFalse(self._tx(common.make_msg(bus, addr, 8)), f"allowed TX {addr=} {bus=}")

  def _button_msg(self, cancel=False, resume=False, counter=None, **buttons):
    values = {"ACC_Cancel": cancel, "ACC_Resume": resume, **buttons}
    if counter is not None:
      values["COUNTER"] = counter
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", 0, values)

  def _adjustment_msg(self, action="ACC_Accel", counter=1):
    return self._button_msg(counter=counter, **{action: True})

  def _set_time(self, now):
    self.now = now
    self.safety.set_timer(now)

  def _advance_active(self, duration):
    # Maintain the 50 Hz ACC source through intentional waits (never leave a >100 ms gap).
    while duration > 0:
      step = min(duration, 100_000)
      self._set_time(self.now + step)
      self._rx(self._pcm_status_msg(True))
      duration -= step

  def _advance_inactive(self, duration):
    while duration > 0:
      step = min(duration, 100_000)
      self._set_time(self.now + step)
      self._rx(self._pcm_status_msg(False))
      duration -= step

  def _prime(self, *, acc_active=True, physical_counter=0):
    self._rx(self._pcm_status_msg(acc_active))
    if acc_active:
      self._advance_active(250_000)
    self._rx(self._user_brake_msg(False))
    self._rx(self._user_gas_msg(0))
    self._rx(self._button_msg(counter=physical_counter))
    self.safety.set_controls_allowed(True)

  def test_only_single_speed_gap_actions_allowed(self):
    for action in self.ACTIONS:
      with self.subTest(action=action):
        self._reset_safety_hooks()
        self._prime()
        self.assertTrue(self._tx(self._adjustment_msg(action)))

  def test_default_and_ram_remain_stock(self):
    for param in (0, ChryslerSafetyFlags.RAM_DT | self.SAFETY_PARAM, ChryslerSafetyFlags.RAM_HD | self.SAFETY_PARAM):
      with self.subTest(param=param):
        self.safety.set_safety_hooks(self.SAFETY_MODEL, param)
        self.safety.set_controls_allowed(True)
        for action in self.ACTIONS:
          msg = self._adjustment_msg(action)
          if param & ChryslerSafetyFlags.RAM_DT:
            msg = libsafety_py.make_CANPacket(0xB1, 2, bytes(msg[0].data)[:3])
          elif param & ChryslerSafetyFlags.RAM_HD:
            msg = libsafety_py.make_CANPacket(0x23A, 2, bytes(msg[0].data)[:3])
          self.assertFalse(self._tx(msg), (param, action))

  def test_requires_controls_allowed_and_active_acc(self):
    for controls_allowed, acc_active in itertools.product((False, True), repeat=2):
      with self.subTest(controls_allowed=controls_allowed, acc_active=acc_active):
        self._reset_safety_hooks()
        self._prime(acc_active=acc_active)
        self.safety.set_controls_allowed(controls_allowed)
        self.assertEqual(controls_allowed and acc_active, self._tx(self._adjustment_msg()))

  def test_acc_active_must_be_continuously_stable(self):
    self._rx(self._pcm_status_msg(True))
    self._rx(self._user_brake_msg(False))
    self._rx(self._user_gas_msg(0))
    self._rx(self._button_msg(counter=0))
    self.assertFalse(self._tx(self._adjustment_msg(counter=1)))

    self._advance_active(249_999)
    self._rx(self._pcm_status_msg(True))
    self._rx(self._user_brake_msg(False))
    self._rx(self._user_gas_msg(0))
    self._rx(self._button_msg(counter=1))
    self.assertFalse(self._tx(self._adjustment_msg(counter=2)))

    self._set_time(self.now + 1)
    self._rx(self._pcm_status_msg(True))
    self._rx(self._user_brake_msg(False))
    self._rx(self._user_gas_msg(0))
    self._rx(self._button_msg(counter=2))
    self.assertTrue(self._tx(self._adjustment_msg(counter=3)))

  def test_no_acc_activation_or_combined_buttons(self):
    self._prime()
    for button in ("ACC_OnOff", "Cruise_OnOff"):
      self.assertFalse(self._tx(self._button_msg(**{button: True})))

    buttons = ("cancel", "resume", *self.ACTIONS, "ACC_OnOff", "Cruise_OnOff")
    for pressed in itertools.combinations(buttons, 2):
      with self.subTest(pressed=pressed):
        kwargs = {button: True for button in pressed if button in ("cancel", "resume")}
        kwargs.update({button: True for button in pressed if button not in ("cancel", "resume")})
        self.assertFalse(self._tx(self._button_msg(**kwargs)))
    self.assertFalse(self._tx(self._button_msg()))

  def test_cancel_and_resume_keep_stock_priority(self):
    # Cancel does not depend on controls, fresh ACC state, CRC, counter, or rate limit.
    cancel = self._button_msg(cancel=True, counter=7)
    cancel[0].data[2] ^= 1
    self.assertTrue(self._tx(cancel))

    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertEqual(controls_allowed, self._tx(self._button_msg(resume=True)))

  def test_brake_gas_and_every_physical_button_override(self):
    for pedal in ("brake", "gas"):
      with self.subTest(pedal=pedal):
        self._reset_safety_hooks()
        self._prime()
        msg = self._user_brake_msg(True) if pedal == "brake" else self._user_gas_msg(1)
        self._rx(msg)
        self.safety.set_controls_allowed(True)
        if pedal == "brake":
          # Isolate the pedal guard from the independently tested physical-stop latch.
          self.safety.safety_a.state.chrysler_acc_stop_latched = False
          self.safety.safety_b.state.chrysler_acc_stop_latched = False
        self.assertFalse(self._tx(self._adjustment_msg()))

    physical_buttons = ("ACC_Cancel", "ACC_Resume", *self.ACTIONS, "ACC_OnOff", "Cruise_OnOff")
    for button in physical_buttons:
      with self.subTest(button=button):
        self._reset_safety_hooks()
        self._prime()
        self._rx(self._button_msg(counter=1, **{button: True}))
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self._adjustment_msg(counter=2)))

  def test_physical_operator_holdoff_includes_cancel_and_main(self):
    for button in ("ACC_Cancel", "ACC_OnOff", "Cruise_OnOff", "ACC_Accel", "ACC_Distance_Inc"):
      for holdoff, expected in ((249_999, False), (250_000, True)):
        with self.subTest(button=button, holdoff=holdoff):
          self._reset_safety_hooks()
          self._set_time(1_000_000)
          self._prime()
          self._rx(self._button_msg(counter=1, **{button: True}))
          self._rx(self._button_msg(counter=2))
          self._advance_active(holdoff)
          self._rx(self._pcm_status_msg(True))
          self._rx(self._user_brake_msg(False))
          self._rx(self._user_gas_msg(0))
          self._rx(self._button_msg(counter=3))
          self.safety.set_controls_allowed(True)
          if button in ("ACC_Cancel", "ACC_OnOff", "Cruise_OnOff"):
            expected = False  # physical stop is latched beyond release/holdoff
          self.assertEqual(expected, self._tx(self._adjustment_msg(counter=4)))

  def test_physical_stop_latches_until_verified_reengagement(self):
    for stop_button in ("ACC_Cancel", "ACC_OnOff", "Cruise_OnOff"):
      with self.subTest(stop_button=stop_button):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self._prime()
        self._rx(self._button_msg(counter=1, **{stop_button: True}))
        self._rx(self._button_msg(counter=2))

        # DAS_3 never drops active. Neither release nor the old active permission can clear the stop.
        self._advance_active(250_000)
        self._rx(self._pcm_status_msg(True))
        self._rx(self._user_brake_msg(False))
        self._rx(self._user_gas_msg(0))
        self._rx(self._button_msg(counter=3))
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self._adjustment_msg(counter=4)))
        self.assertFalse(self._tx(self._button_msg(counter=4, ACC_Resume=True)))
        self.assertTrue(self._tx(self._button_msg(counter=4, ACC_Cancel=True)))

        # Physical RES alone is insufficient: observe ACC inactive, then a fresh verified active session.
        self._rx(self._pcm_status_msg(False))
        self._rx(self._button_msg(counter=4, ACC_Resume=True))
        self._rx(self._button_msg(counter=5))
        self._rx(self._pcm_status_msg(True))
        self._rx(self._user_brake_msg(False))
        self._rx(self._user_gas_msg(0))
        self._rx(self._button_msg(counter=6))
        self.assertFalse(self._tx(self._adjustment_msg(counter=7)))  # continuous-active timer restarted

        self._advance_active(250_000)
        self._rx(self._pcm_status_msg(True))
        self._rx(self._user_brake_msg(False))
        self._rx(self._user_gas_msg(0))
        self._rx(self._button_msg(counter=7))
        self.safety.set_controls_allowed(True)
        self.assertTrue(self._tx(self._button_msg(counter=7, ACC_Resume=True)))
        self.assertTrue(self._tx(self._adjustment_msg(counter=8)))

  def test_active_sample_gap_latches_stop_and_restarts_session(self):
    self._prime()
    self._set_time(self.now + 100_001)
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._button_msg(counter=1, ACC_Resume=True)))  # TX observes stale session

    self._rx(self._pcm_status_msg(True))
    self._advance_active(250_000)
    self._rx(self._pcm_status_msg(True))
    self._rx(self._user_brake_msg(False))
    self._rx(self._user_gas_msg(0))
    self._rx(self._button_msg(counter=1))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._adjustment_msg(counter=2)))
    self.assertFalse(self._tx(self._button_msg(counter=2, ACC_Resume=True)))

    # RES while the old active level persists still cannot clear the latched session stop.
    self._rx(self._button_msg(counter=2, ACC_Resume=True))
    self._rx(self._button_msg(counter=3))
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self._tx(self._button_msg(counter=3, ACC_Resume=True)))

    self._rx(self._pcm_status_msg(False))
    self._rx(self._button_msg(counter=4, ACC_Decel=True))  # physical SET is also verified engagement
    self._rx(self._button_msg(counter=5))
    self._rx(self._pcm_status_msg(True))
    self._advance_active(250_000)
    self._rx(self._pcm_status_msg(True))
    self._rx(self._user_brake_msg(False))
    self._rx(self._user_gas_msg(0))
    self._rx(self._button_msg(counter=6))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._button_msg(counter=6, ACC_Resume=True)))
    self.assertTrue(self._tx(self._adjustment_msg(counter=7)))

  def test_reengagement_proof_has_freshness_limits(self):
    for stale in ("driver", "physical", "missing_physical"):
      with self.subTest(stale=stale):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self._prime()
        self._rx(self._pcm_status_msg(False))
        self._rx(self._button_msg(counter=1, ACC_Cancel=True))
        self._rx(self._button_msg(counter=2, ACC_Resume=True))
        self._rx(self._button_msg(counter=3))
        if stale == "driver":
          self._advance_inactive(250_001)
        elif stale == "physical":
          self._advance_inactive(100_001)
        else:
          # Defensive corruption guard: pending engagement requires a physical sample to exist.
          self.safety.safety_a.state.chrysler_acc_physical_buttons_seen = False
          self.safety.safety_b.state.chrysler_acc_physical_buttons_seen = False
        self._rx(self._pcm_status_msg(True))
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self._button_msg(counter=4, ACC_Resume=True)))
        self.assertFalse(self._tx(self._adjustment_msg(counter=4)))

  def test_stale_session_guard_before_first_das_sample(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self.safety.safety_a.state.chrysler_acc_active_seen)
    self.assertTrue(self._tx(self._button_msg(counter=1, resume=True)))

  def test_inconsistent_active_seen_state_starts_new_session(self):
    self._prime()
    self.safety.safety_a.state.chrysler_acc_active_seen = False
    self.safety.safety_b.state.chrysler_acc_active_seen = False
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.safety_a.state.chrysler_acc_active_seen)
    self.assertFalse(self.safety.safety_a.state.chrysler_acc_stop_latched)

  def test_all_prerequisites_have_bounded_age(self):
    # Exactly 100 ms old is accepted.
    self._prime()
    self._set_time(self.now + 100_000)
    self.assertTrue(self._tx(self._adjustment_msg()))

    # Refresh every input except the one under test; that input alone must fail closed.
    for stale in ("acc", "brake", "gas", "buttons"):
      with self.subTest(stale=stale):
        self._reset_safety_hooks()
        self._set_time(1_000_000)
        self._prime()
        for copy in (self.safety.safety_a, self.safety.safety_b):
          if stale == "acc":
            copy.state.chrysler_acc_active = False
          elif stale == "brake":
            copy.state.chrysler_acc_brake_ts = self.now - 100_001
          elif stale == "gas":
            copy.state.chrysler_acc_gas_ts = self.now - 100_001
          else:
            copy.state.chrysler_acc_physical_buttons_ts = self.now - 100_001
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self._adjustment_msg(counter=2)))

  def test_tx_checksum_counter_and_rollover(self):
    for counter in (0, 2, 15):
      with self.subTest(counter=counter):
        self._reset_safety_hooks()
        self._prime()
        self.assertFalse(self._tx(self._adjustment_msg(counter=counter)))

    self._reset_safety_hooks()
    self._prime()
    bad_checksum = self._adjustment_msg()
    bad_checksum[0].data[2] ^= 1
    self.assertFalse(self._tx(bad_checksum))

    self._reset_safety_hooks()
    self._prime(physical_counter=15)
    self.assertTrue(self._tx(self._adjustment_msg(counter=0)))

  def test_rate_limit_and_one_adjustment_per_physical_sample(self):
    self._prime()
    self.assertTrue(self._tx(self._adjustment_msg(counter=1)))
    self.assertFalse(self._tx(self._adjustment_msg(counter=1)))

    # A fresh physical sample does not bypass the 50 ms interval.
    self._set_time(self.now + 20_000)
    self._rx(self._button_msg(counter=1))
    self.assertFalse(self._tx(self._adjustment_msg(counter=2)))

    self._set_time(self.now + 30_000)
    self._rx(self._button_msg(counter=2))
    self.assertTrue(self._tx(self._adjustment_msg(counter=3)))

  def test_loopback_cannot_supply_physical_prerequisite(self):
    self._rx(self._pcm_status_msg(True))
    self._advance_active(250_000)
    self._rx(self._pcm_status_msg(True))
    self._rx(self._user_brake_msg(False))
    self._rx(self._user_gas_msg(0))
    for flag in ("returned", "rejected"):
      msg = self._button_msg(counter=0)
      setattr(msg[0], flag, 1)
      self._rx(msg)
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._adjustment_msg()))

  def test_heartbeat_still_revokes_adjustments(self):
    self._prime()
    self.safety.safety_heartbeat(False)
    for _ in range(3):
      self.safety.safety_heartbeat_check()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._adjustment_msg()))


if __name__ == "__main__":
  unittest.main()
