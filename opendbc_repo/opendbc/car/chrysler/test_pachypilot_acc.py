import unittest
from dataclasses import FrozenInstanceError
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.chrysler.carcontroller import CarController
from opendbc.car.chrysler.carstate import CarState
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.pachypilot_acc import (
  PACHYPILOT_ACC_ACK_TIMEOUT_NS,
  PACHYPILOT_ACC_READBACK_MAX_AGE_NS,
  PachypilotAccController,
  PachypilotAccReadback,
)
from opendbc.car.chrysler.values import CAR, DBC, ChryslerSafetyFlags
from opendbc.car.common.conversions import Conversions as CV


def make_cp(enabled=True, car=CAR.CHRYSLER_PACIFICA_2019_HYBRID):
  CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False)
  if enabled:
    CP.safetyConfigs[0].safetyParam |= ChryslerSafetyFlags.PACHYPILOT_ACC.value
  return CP


def make_readback(now_nanos, speed_kph=80., gap=2, **manual):
  return PachypilotAccReadback(
    observed_at_ns=now_nanos,
    follow_distance_bars=gap,
    observed_set_speed_mps=speed_kph * CV.KPH_TO_MS,
    manual_speed_pressed=manual.get("manual_speed", False),
    manual_gap_pressed=manual.get("manual_gap", False),
    manual_cancel_pressed=manual.get("manual_cancel", False),
    manual_engage_pressed=manual.get("manual_engage", False),
    manual_main_pressed=manual.get("manual_main", False),
    physical_observed_at_ns=manual.get("physical_observed_at_ns", now_nanos),
    das_4_observed_at_ns=manual.get("das_4_observed_at_ns", now_nanos),
    observed_set_speed_mph=manual.get("speed_mph", speed_kph * CV.KPH_TO_MPH),
  )


def make_control_state(now_nanos, **kwargs):
  out = structs.CarState()
  out.cruiseState.enabled = kwargs.get("engaged", True)
  out.cruiseState.available = kwargs.get("available", True)
  out.cruiseState.nonAdaptive = kwargs.get("non_adaptive", False)
  out.accFaulted = kwargs.get("faulted", False)
  out.gasPressed = kwargs.get("gas", False)
  out.brakePressed = kwargs.get("brake", False)
  readback = make_readback(now_nanos, speed_kph=kwargs.get("speed_kph", 80.), gap=kwargs.get("gap_bars", 2),
                           manual_speed=kwargs.get("manual_speed", False), manual_gap=kwargs.get("manual_gap", False),
                           manual_cancel=kwargs.get("manual_cancel", False), manual_engage=kwargs.get("manual_engage", False),
                           manual_main=kwargs.get("manual_main", False),
                           physical_observed_at_ns=kwargs.get("physical_observed_at_ns", now_nanos),
                           das_4_observed_at_ns=kwargs.get("das_4_observed_at_ns", now_nanos),
                           speed_mph=kwargs.get("speed_mph", kwargs.get("speed_kph", 80.) * CV.KPH_TO_MPH))
  return SimpleNamespace(out=out, pachypilot_acc_readback=lambda: readback)


def make_control(**kwargs):
  CC = structs.CarControl()
  CC.enabled = kwargs.get("enabled", True)
  CC.cruiseControl.cancel = kwargs.get("cancel", False)
  CC.cruiseControl.resume = kwargs.get("resume", False)
  return CC


class TestPachypilotAccReadback(unittest.TestCase):
  def setUp(self):
    self.CP = make_cp()
    self.CS = CarState(self.CP)
    self.parsers = CarState.get_can_parsers(self.CP)
    self.packer = CANPacker(DBC[self.CP.carFingerprint][Bus.pt])
    # The stock parser lazily subscribes on its first state update.
    self.CS.update(self.parsers)

  def feed(self, now_nanos, counter=0, speed_kph=80., gap=2, buttons=None, das_4_ts=None, speed_mph=None):
    buttons = buttons or {}
    das_3 = self.packer.make_can_msg("DAS_3", 0, {"ACC_AVAILABLE": 1, "ACC_ACTIVE": 1, "COUNTER": counter})
    speed_mph = round(speed_kph * CV.KPH_TO_MPH) if speed_mph is None else speed_mph
    das_4 = self.packer.make_can_msg("DAS_4", 0, {"ACC_SET_SPEED_KPH": speed_kph, "ACC_SET_SPEED_MPH": speed_mph,
                                                  "ACC_DISTANCE_CONFIG_2": gap, "ACC_STATE": 3})
    cruise = self.packer.make_can_msg("CRUISE_BUTTONS", 0, {"COUNTER": counter, **buttons})
    if das_4_ts is not None:
      self.parsers[Bus.pt].update([das_4_ts, [das_4]])
      messages = [das_3, cruise]
    else:
      messages = [das_3, das_4, cruise]
    self.parsers[Bus.pt].update([now_nanos, messages])
    self.parsers[Bus.cam].update([now_nanos, []])
    return self.CS.update(self.parsers)

  def test_coherent_immutable_readback(self):
    now = 1_000_000_000
    ret = self.feed(now, speed_kph=80., gap=2, das_4_ts=now - 20_000_000)
    readback = self.CS.pachypilot_acc_readback()
    self.assertIsNotNone(readback)
    self.assertEqual(readback.observed_at_ns, now - 20_000_000)
    self.assertAlmostEqual(readback.observed_set_speed_mps, ret.cruiseState.speed, delta=1e-6)
    self.assertEqual(readback.follow_distance_bars, 2)
    self.assertFalse(readback.manual_speed_pressed)
    with self.assertRaises(FrozenInstanceError):
      readback.follow_distance_bars = 3

  def test_incoherent_das_4_speed_units_fail_closed(self):
    self.feed(1_000_000_000, speed_kph=80., speed_mph=0.)
    self.assertIsNone(self.CS.pachypilot_acc_readback())

  def test_manual_buttons_and_separate_main_switch(self):
    now = 1_000_000_000
    self.feed(now, buttons={"ACC_Accel": 1, "ACC_Distance_Inc": 1, "ACC_Cancel": 1})
    readback = self.CS.pachypilot_acc_readback()
    self.assertTrue(readback.manual_speed_pressed)
    self.assertTrue(readback.manual_gap_pressed)
    self.assertTrue(readback.manual_cancel_pressed)
    self.assertTrue(readback.manual_engage_pressed)

    self.feed(now + 20_000_000, counter=1, buttons={"ACC_Distance_Dec": 1, "ACC_Resume": 1})
    readback = self.CS.pachypilot_acc_readback()
    self.assertTrue(readback.manual_gap_pressed)
    self.assertTrue(readback.manual_engage_pressed)
    self.assertFalse(readback.manual_speed_pressed)

    for button in ("ACC_OnOff", "Cruise_OnOff"):
      self.feed(now + 40_000_000 + 20_000_000 * (button == "Cruise_OnOff"), counter=2 + (button == "Cruise_OnOff"), buttons={button: 1})
      readback = self.CS.pachypilot_acc_readback()
      self.assertFalse(readback.manual_speed_pressed)
      self.assertFalse(readback.manual_gap_pressed)
      self.assertTrue(readback.manual_cancel_pressed)  # conservative fresh stop-event hold
      self.assertFalse(readback.manual_engage_pressed)
      self.assertTrue(readback.manual_main_pressed)

  def test_ambiguous_stop_press_release_same_batch_is_retained(self):
    now = 1_000_000_000
    self.feed(now)
    self.CS._pachypilot_acc_note_cruise_button_tx(now + 10_000_000, 1, cancel=True, acc_on_off=True)
    press_at = now + 20_000_000
    messages = [
      self.packer.make_can_msg("DAS_3", 0, {"ACC_AVAILABLE": 1, "ACC_ACTIVE": 1, "COUNTER": 1}),
      self.packer.make_can_msg("DAS_4", 0, {"ACC_SET_SPEED_KPH": 80, "ACC_SET_SPEED_MPH": 50, "ACC_DISTANCE_CONFIG_2": 2, "ACC_STATE": 3}),
      self.packer.make_can_msg("CRUISE_BUTTONS", 0, {"COUNTER": 1, "ACC_Cancel": 1, "ACC_OnOff": 1}),
      self.packer.make_can_msg("CRUISE_BUTTONS", 0, {"COUNTER": 2}),
    ]
    self.parsers[Bus.pt].update([press_at, messages])
    self.parsers[Bus.cam].update([press_at, []])
    self.CS.update(self.parsers)
    readback = self.CS.pachypilot_acc_readback()
    self.assertTrue(readback.manual_cancel_pressed)
    self.assertTrue(readback.manual_main_pressed)
    self.assertEqual(readback.physical_observed_at_ns, press_at)

    neutral_at = press_at + 20_000_000
    self.feed(neutral_at, counter=3)
    readback = self.CS.pachypilot_acc_readback()
    self.assertTrue(readback.manual_cancel_pressed)
    self.assertTrue(readback.manual_main_pressed)
    self.assertEqual(readback.physical_observed_at_ns, neutral_at)
    self.assertEqual(readback.observed_at_ns, press_at)

    self.feed(press_at + PACHYPILOT_ACC_READBACK_MAX_AGE_NS + 1, counter=4)
    readback = self.CS.pachypilot_acc_readback()
    self.assertFalse(readback.manual_cancel_pressed)
    self.assertFalse(readback.manual_main_pressed)

  def test_stale_readback_fails_closed(self):
    now = 1_000_000_000
    self.feed(now)
    self.assertIsNotNone(self.CS.pachypilot_acc_readback())
    stale_at = now + PACHYPILOT_ACC_READBACK_MAX_AGE_NS + 1
    self.parsers[Bus.pt].update([stale_at, []])
    self.parsers[Bus.cam].update([stale_at, []])
    self.CS.update(self.parsers)
    self.assertIsNone(self.CS.pachypilot_acc_readback())

  def test_matching_echo_is_not_physical_but_cancel_is_stop_evidence(self):
    now = 1_000_000_000
    self.feed(now)
    self.CS._pachypilot_acc_note_cruise_button_tx(now + 1, 1, accel=True)
    self.feed(now + 20_000_000, counter=1, buttons={"ACC_Accel": 1})
    readback = self.CS.pachypilot_acc_readback()
    self.assertFalse(readback.manual_speed_pressed)
    self.assertFalse(readback.manual_engage_pressed)
    self.assertEqual(readback.observed_at_ns, now)

    self.CS._pachypilot_acc_note_cruise_button_tx(now + 21_000_000, 2, cancel=True)
    self.feed(now + 40_000_000, counter=2, buttons={"ACC_Cancel": 1})
    self.assertTrue(self.CS.pachypilot_acc_readback().manual_cancel_pressed)

    for counter, button, alias in ((3, "ACC_OnOff", "acc_on_off"), (4, "Cruise_OnOff", "cruise_on_off")):
      self.CS._pachypilot_acc_note_cruise_button_tx(now + (counter + 1) * 10_000_000, counter, **{alias: True})
      self.feed(now + (counter + 1) * 10_000_000 + 1, counter=counter, buttons={button: 1})
      readback = self.CS.pachypilot_acc_readback()
      self.assertTrue(readback.manual_main_pressed)
      self.assertFalse(readback.manual_engage_pressed)

  def test_mid_cycle_opt_in_still_filters_stock_resume_echo(self):
    now = 1_000_000_000
    self.CP.safetyConfigs[0].safetyParam &= ~ChryslerSafetyFlags.PACHYPILOT_ACC.value
    self.CS.update(self.parsers)
    self.CP.safetyConfigs[0].safetyParam |= ChryslerSafetyFlags.PACHYPILOT_ACC.value
    self.CS._pachypilot_acc_note_cruise_button_tx(now, 1, resume=True)
    self.feed(now, counter=1, buttons={"ACC_Resume": 1})
    self.assertIsNone(self.CS.pachypilot_acc_readback())
    self.feed(now + 20_000_000, counter=2)
    self.assertFalse(self.CS.pachypilot_acc_readback().manual_engage_pressed)

  def test_lazy_opt_in_does_not_change_parser_subscriptions_or_validity(self):
    stock_CP = make_cp(enabled=False)
    stock_CS = CarState(stock_CP)
    stock_parsers = CarState.get_can_parsers(stock_CP)
    self.assertIsNone(stock_CS.pachypilot_acc_readback())
    enabled_parsers = CarState.get_can_parsers(self.CP)
    self.assertEqual({bus: cp.addresses for bus, cp in stock_parsers.items()}, {bus: cp.addresses for bus, cp in enabled_parsers.items()})

    now = 1_000_000_000
    self.feed(now)
    stock_packer = CANPacker(DBC[stock_CP.carFingerprint][Bus.pt])
    stock_messages = [
      stock_packer.make_can_msg("DAS_3", 0, {"ACC_AVAILABLE": 1, "ACC_ACTIVE": 1}),
      stock_packer.make_can_msg("DAS_4", 0, {"ACC_SET_SPEED_KPH": 80, "ACC_SET_SPEED_MPH": 50, "ACC_DISTANCE_CONFIG_2": 2}),
      stock_packer.make_can_msg("CRUISE_BUTTONS", 0, {}),
    ]
    stock_CS.update(stock_parsers)
    stock_parsers[Bus.pt].update([now, stock_messages])
    stock_parsers[Bus.cam].update([now, []])
    stock_CS.update(stock_parsers)
    self.assertEqual({bus: cp.addresses for bus, cp in stock_parsers.items()}, {bus: cp.addresses for bus, cp in self.parsers.items()})
    self.assertEqual({bus: cp.can_valid for bus, cp in stock_parsers.items()}, {bus: cp.can_valid for bus, cp in self.parsers.items()})


class TestPachypilotAccController(unittest.TestCase):
  def setUp(self):
    self.CP = make_cp()
    self.controller = PachypilotAccController(self.CP)
    self.now = 1_000_000_000

  def update(self, targets=None, CS=None, CC=None, now=None, button_ready=True):
    if targets is not None:
      self.controller.set_targets(**targets)
    return self.controller.update(CC or make_control(), CS or make_control_state(self.now),
                                  self.now if now is None else now, button_ready)

  def test_one_function_and_unit_ambiguous_acknowledgement(self):
    targets = {"speed_mps": 51 * CV.MPH_TO_MS, "gap_bars": 0, "is_metric": False}
    self.assertEqual(self.update(targets), "accel")
    self.assertIsNone(self.update(now=self.now + 10_000_000))
    CS = make_control_state(self.now + 100_000_000, speed_kph=82., speed_mph=51.)
    self.assertEqual(self.update(targets, CS=CS, now=self.now + 100_000_000), "distance_dec")

  def test_speed_step_is_cap_safe_under_both_unit_hypotheses(self):
    self.assertIsNone(self.update({"speed_mps": 80.9 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}))
    self.assertIsNone(self.update({"speed_mps": 50.9 * CV.MPH_TO_MS, "gap_bars": None, "is_metric": False}))
    self.assertEqual(self.update({"speed_mps": 51. * CV.MPH_TO_MS, "gap_bars": None, "is_metric": False}), "accel")

  def test_unit_direction_disagreement_blocks_new_send(self):
    # 80.1 kph is above the displayed 80 kph, but below the displayed 50 mph.
    self.assertIsNone(self.update({"speed_mps": 80.1 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}))
    self.assertEqual(self.update({"speed_mps": 51. * CV.MPH_TO_MS, "gap_bars": None, "is_metric": False}), "accel")

  def test_ack_requires_new_das_4_sample_after_send(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(targets), "accel")
    self.now += 50_000_000
    old_sample = make_control_state(self.now, speed_kph=81., das_4_observed_at_ns=1_000_000_000)
    self.assertIsNone(self.update(targets, CS=old_sample))
    self.assertIsNotNone(self.controller._action)
    self.now += 50_000_000
    new_sample = make_control_state(self.now, speed_kph=81., das_4_observed_at_ns=self.now)
    self.assertIsNone(self.update(CS=new_sample))
    self.assertIsNone(self.controller._action)

  def test_gap_ack_requires_new_das_4_sample_after_send(self):
    targets = {"speed_mps": None, "gap_bars": 1, "is_metric": True}
    self.assertEqual(self.update(targets), "distance_dec")
    self.now += 50_000_000
    old_sample = make_control_state(self.now, gap_bars=1, das_4_observed_at_ns=1_000_000_000)
    self.assertIsNone(self.update(targets, CS=old_sample))
    self.assertIsNotNone(self.controller._action)
    self.now += 50_000_000
    new_sample = make_control_state(self.now, gap_bars=1, das_4_observed_at_ns=self.now)
    self.assertIsNone(self.update(targets, CS=new_sample))
    self.assertIsNone(self.controller._action)

  def test_pause_with_no_ack_preserves_send_and_matching_permission_allows_retry(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(targets), "accel")
    self.now += PACHYPILOT_ACC_ACK_TIMEOUT_NS
    paused = make_control(enabled=False)
    self.assertIsNone(self.update(targets, CC=paused))
    self.assertIsNotNone(self.controller._action)
    self.assertEqual(self.controller._action.attempts, 1)
    self.now += PACHYPILOT_ACC_ACK_TIMEOUT_NS
    self.assertIsNone(self.update())
    self.assertIsNotNone(self.controller._action)
    self.now += 10_000_000
    self.assertEqual(self.update(targets), "accel")
    self.assertEqual(self.controller._action.attempts, 2)

  def test_bad_ack_during_pause_latches(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(targets), "accel")
    self.now += 50_000_000
    CS = make_control_state(self.now, speed_kph=83.)
    self.assertIsNone(self.update(targets, CC=make_control(enabled=False), CS=CS))
    self.assertTrue(self.controller._latched)
    self.now += 100_000_000
    self.assertIsNone(self.update({"speed_mps": 100 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}))

  def test_revoked_target_never_retries_cached_action(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(targets), "accel")
    self.now += PACHYPILOT_ACC_ACK_TIMEOUT_NS
    self.assertIsNone(self.update({"speed_mps": None, "gap_bars": None, "is_metric": True}))
    self.assertIsNotNone(self.controller._action)
    self.now += PACHYPILOT_ACC_ACK_TIMEOUT_NS
    self.assertIsNone(self.update())
    self.assertIsNotNone(self.controller._action)

  def test_missing_target_never_retries_cached_action(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(targets), "accel")
    self.now += PACHYPILOT_ACC_ACK_TIMEOUT_NS
    self.assertIsNone(self.update())
    self.now += PACHYPILOT_ACC_ACK_TIMEOUT_NS
    self.assertIsNone(self.update())

  def test_wrong_or_multi_step_ack_latches_despite_target_changes(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(targets), "accel")
    self.now += 50_000_000
    CS = make_control_state(self.now, speed_kph=83.)
    self.assertIsNone(self.update(targets, CS=CS))
    for target in (91., 89., 100.):
      self.now += 100_000_000
      changed = {"speed_mps": target * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
      CS = make_control_state(self.now, speed_kph=83.)
      self.assertIsNone(self.update(changed, CS=CS))

  def test_manual_intervention_releases_latch(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    for manual_input in ("manual_speed", "manual_gap", "manual_engage"):
      with self.subTest(manual_input=manual_input):
        self.controller = PachypilotAccController(self.CP)
        self.now = 1_000_000_000
        self.assertEqual(self.update(targets), "accel")
        self.now += 50_000_000
        self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83.)))
        self.now += 100_000_000
        self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83., **{manual_input: True})))
        self.now += 100_000_000
        self.assertEqual(self.update(targets, CS=make_control_state(self.now, speed_kph=83.)), "accel")

  def test_cancel_and_main_never_release_latch(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    for manual_input in ("manual_cancel", "manual_main"):
      with self.subTest(manual_input=manual_input):
        self.controller = PachypilotAccController(self.CP)
        self.now = 1_000_000_000
        self.assertEqual(self.update(targets), "accel")
        self.now += 50_000_000
        self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83.)))
        self.now += 100_000_000
        self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83., **{manual_input: True})))
        self.now += 100_000_000
        self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83.)))

  def test_main_blocks_retry_and_preserves_unresolved_action(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(targets), "accel")
    self.now += 50_000_000
    self.assertIsNone(self.update(targets, CS=make_control_state(self.now, manual_main=True)))
    self.assertIsNotNone(self.controller._action)
    self.now += PACHYPILOT_ACC_ACK_TIMEOUT_NS
    self.assertIsNone(self.update())
    self.assertIsNotNone(self.controller._action)

  def test_stale_manual_input_does_not_release_latch(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(targets), "accel")
    self.now += 50_000_000
    self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83.)))
    stale_manual = make_control_state(self.now, speed_kph=83., manual_speed=True)
    stale_manual.pachypilot_acc_readback = lambda: make_readback(
      self.now - PACHYPILOT_ACC_READBACK_MAX_AGE_NS - 1, speed_kph=83., manual_speed=True)
    self.assertIsNone(self.update(targets, CS=stale_manual))
    self.now += 100_000_000
    self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83.)))

  def test_stale_acc_loss_does_not_advance_reengagement_or_release_latch(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(targets), "accel")
    self.now += 50_000_000
    self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83.)))

    stale_loss = make_control_state(self.now, speed_kph=83., engaged=False)
    stale_loss.pachypilot_acc_readback = lambda: make_readback(
      self.now - PACHYPILOT_ACC_READBACK_MAX_AGE_NS - 1, speed_kph=83.)
    self.assertIsNone(self.update(targets, CS=stale_loss))
    self.now += 100_000_000
    self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83., engaged=True)))
    self.now += 100_000_000
    self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83., engaged=False)))
    self.now += 100_000_000
    self.assertEqual(self.update(targets, CS=make_control_state(self.now, speed_kph=83., engaged=True)), "accel")

  def test_actual_acc_loss_and_reengagement_releases_latch(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(targets), "accel")
    self.now += 50_000_000
    self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83.)))
    self.now += 100_000_000
    self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83., engaged=False)))
    self.now += 100_000_000
    self.assertEqual(self.update(targets, CS=make_control_state(self.now, speed_kph=83.)), "accel")

  def test_retry_exhaustion_latches(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(targets), "accel")
    for _ in range(2):
      self.now += PACHYPILOT_ACC_ACK_TIMEOUT_NS
      self.assertEqual(self.update(targets), "accel")
    self.now += PACHYPILOT_ACC_ACK_TIMEOUT_NS
    self.assertIsNone(self.update(targets))
    self.now += 100_000_000
    self.assertIsNone(self.update({"speed_mps": 100 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}))

  def test_target_churn_neither_retries_nor_resets_retry_budget(self):
    original = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    changed = {"speed_mps": 91 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(original), "accel")
    for targets, expected_result, expected_attempts in ((changed, None, 1), (original, "accel", 2),
                                                        (changed, None, 2), (original, "accel", 3)):
      self.now += PACHYPILOT_ACC_ACK_TIMEOUT_NS
      self.assertEqual(self.update(targets), expected_result)
      self.assertEqual(self.controller._action.attempts, expected_attempts)
    self.now += PACHYPILOT_ACC_ACK_TIMEOUT_NS
    self.assertIsNone(self.update(changed))
    self.assertTrue(self.controller._latched)
    self.assertIsNone(self.controller._action)

  def test_throttle_preserves_pending_action_and_latch(self):
    targets = {"speed_mps": 90 * CV.KPH_TO_MS, "gap_bars": None, "is_metric": True}
    self.assertEqual(self.update(targets), "accel")
    self.now += PACHYPILOT_ACC_ACK_TIMEOUT_NS
    self.assertIsNone(self.update(targets, button_ready=False))
    self.now += 1_000_000
    self.assertEqual(self.update(targets), "accel")
    self.now += 50_000_000
    self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83.)))
    self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83.), button_ready=False))
    self.assertIsNone(self.update(targets, CS=make_control_state(self.now, speed_kph=83.)))

  def test_all_control_stock_and_driver_gates(self):
    cases = (
      ({"enabled": False}, {}), ({"cancel": True}, {}), ({"resume": True}, {}),
      ({}, {"engaged": False}), ({}, {"available": False}), ({}, {"non_adaptive": True}), ({}, {"faulted": True}),
      ({}, {"gas": True}), ({}, {"brake": True}), ({}, {"manual_speed": True}), ({}, {"manual_gap": True}),
      ({}, {"manual_cancel": True}), ({}, {"manual_engage": True}), ({}, {"manual_main": True}),
    )
    for control, state in cases:
      with self.subTest(control=control, state=state):
        controller = PachypilotAccController(self.CP)
        controller.set_targets(speed_mps=90 * CV.KPH_TO_MS, gap_bars=0, is_metric=True)
        self.assertIsNone(controller.update(make_control(**control), make_control_state(self.now, **state), self.now))

  def test_stale_readback_and_non_pacifica_never_operate(self):
    self.controller.set_targets(speed_mps=90 * CV.KPH_TO_MS, gap_bars=None, is_metric=True)
    CS = make_control_state(self.now - PACHYPILOT_ACC_READBACK_MAX_AGE_NS - 1)
    self.assertIsNone(self.controller.update(make_control(), CS, self.now))
    for CP in (make_cp(enabled=False), make_cp(car=CAR.RAM_1500_5TH_GEN)):
      controller = PachypilotAccController(CP)
      controller.set_targets(speed_mps=90 * CV.KPH_TO_MS, gap_bars=None, is_metric=True)
      self.assertIsNone(controller.update(make_control(), make_control_state(self.now), self.now))

  def test_invalid_targets_revoke_permission(self):
    for targets in ({"speed_mps": float("nan"), "gap_bars": None, "is_metric": True},
                    {"speed_mps": 20., "gap_bars": 4, "is_metric": True},
                    {"speed_mps": 20., "gap_bars": None, "is_metric": 1}):
      with self.subTest(targets=targets):
        self.controller.set_targets(**targets)
        self.assertIsNone(self.controller.update(make_control(), make_control_state(self.now), self.now))


class TestPachypilotAccIntegration(unittest.TestCase):
  def test_controller_lazy_current_safety_param(self):
    CP = make_cp(enabled=False)
    controller = CarController({Bus.pt: DBC[CP.carFingerprint][Bus.pt]}, CP)
    controller.set_pachypilot_cruise_targets(speed_mps=25., gap_bars=2, is_metric=True)
    self.assertIsNone(controller._pachypilot_acc)
    CP.safetyConfigs[0].safetyParam |= ChryslerSafetyFlags.PACHYPILOT_ACC.value
    controller.set_pachypilot_cruise_targets(speed_mps=25., gap_bars=2, is_metric=True)
    self.assertIsNotNone(controller._pachypilot_acc)
    CP.safetyConfigs[0].safetyParam &= ~ChryslerSafetyFlags.PACHYPILOT_ACC.value
    controller.set_pachypilot_cruise_targets(speed_mps=25., gap_bars=2, is_metric=True)
    self.assertIsNone(controller._pachypilot_acc)


if __name__ == "__main__":
  unittest.main()
