import types
import unittest

from opendbc.car.structs import car
from openpilot.cereal import log

from openpilot.pachypilot.ui.jve_hud_state import (
  HIDDEN, AccState, PedalState, acc_state_from, compute_hud_state, is_supported_platform, pedal_state_from, tint_rgba,
)


def make_cp(fingerprint="CHRYSLER_PACIFICA_2019_HYBRID", brand="chrysler", pcm_cruise=True, op_long=False, not_car=False):
  cp = car.CarParams.new_message()
  cp.carFingerprint = fingerprint
  cp.brand = brand
  cp.pcmCruise = pcm_cruise
  cp.openpilotLongitudinalControl = op_long
  cp.notCar = not_car
  return cp.as_reader()


def make_cs(available=True, enabled=False, faulted=False, non_adaptive=False, gas=False, brake=False,
            can_valid=True, can_timeout=False):
  cs = car.CarState.new_message()
  cs.cruiseState.available = available
  cs.cruiseState.enabled = enabled
  cs.cruiseState.nonAdaptive = non_adaptive
  cs.accFaulted = faulted
  cs.gasPressed = gas
  cs.brakePressed = brake
  cs.canValid = can_valid
  cs.canTimeout = can_timeout
  return cs.as_reader()


def make_ss(authorized=True, enabled=False, alert_size=0):
  ss = log.SelfdriveState.new_message()
  ss.pachypilotLateralAuthorized = authorized
  ss.enabled = enabled
  ss.alertSize = alert_size
  return ss.as_reader()


def make_cc(lat_active=True, enabled=False, long_active=False):
  cc = car.CarControl.new_message()
  cc.latActive = lat_active
  cc.enabled = enabled
  cc.longActive = long_active
  return cc.as_reader()


LIVE = {"started": True, "received": True, "alive": True, "valid": True}
LATERAL_LIVE = {"lateral_received": True, "lateral_alive": True, "lateral_valid": True}


class TestPlatformGate(unittest.TestCase):
  def test_pacifica_hybrid_supported(self):
    self.assertTrue(is_supported_platform(make_cp()))

  def test_other_platforms_rejected(self):
    for kwargs in ({"fingerprint": "CHRYSLER_PACIFICA_2020"}, {"fingerprint": "CHRYSLER_PACIFICA_2018_HYBRID"},
                   {"fingerprint": "JEEP_GRAND_CHEROKEE"}, {"fingerprint": "MOCK"}, {"brand": "toyota"},
                   {"pcm_cruise": False}, {"op_long": True}, {"not_car": True}):
      with self.subTest(**kwargs):
        self.assertFalse(is_supported_platform(make_cp(**kwargs)))

  def test_missing_cp(self):
    self.assertFalse(is_supported_platform(None))
    self.assertEqual(compute_hud_state(None, make_cs(), **LIVE), HIDDEN)


class TestAccState(unittest.TestCase):
  def test_table(self):
    self.assertEqual(acc_state_from(False, False, False, False), AccState.OFF)
    self.assertEqual(acc_state_from(True, False, False, False), AccState.READY)
    self.assertEqual(acc_state_from(True, True, False, False), AccState.ACTIVE)
    # inconsistent / faulted / non-adaptive: don't guess
    self.assertEqual(acc_state_from(False, True, False, False), AccState.UNKNOWN)
    self.assertEqual(acc_state_from(True, True, True, False), AccState.UNKNOWN)
    self.assertEqual(acc_state_from(True, False, False, True), AccState.UNKNOWN)

  def test_compute_ready_vs_active(self):
    self.assertEqual(compute_hud_state(make_cp(), make_cs(available=True, enabled=False), **LIVE).acc, AccState.READY)
    self.assertEqual(compute_hud_state(make_cp(), make_cs(available=True, enabled=True), **LIVE).acc, AccState.ACTIVE)
    self.assertEqual(compute_hud_state(make_cp(), make_cs(available=False), **LIVE).acc, AccState.OFF)


class TestSteerAssistState(unittest.TestCase):
  def compute(self, *, cs=None, ss=None, cc=None, **flags):
    return compute_hud_state(make_cp(), cs or make_cs(available=True, enabled=False),
                             selfdrive_state=ss or make_ss(), car_control=cc or make_cc(),
                             **LIVE, **(LATERAL_LIVE | flags))

  def test_verified_steering_only_active(self):
    state = self.compute()
    self.assertTrue(state.show_steer_assist)
    self.assertEqual(state.acc, AccState.READY)

  def test_permission_or_request_alone_is_not_active(self):
    self.assertFalse(self.compute(cc=make_cc(lat_active=False)).show_steer_assist)
    self.assertFalse(self.compute(ss=make_ss(authorized=False)).show_steer_assist)
    self.assertFalse(self.compute(ss=make_ss(authorized=False), cc=make_cc(lat_active=False)).show_steer_assist)

  def test_only_standby_factory_acc(self):
    for cs in (make_cs(available=False, enabled=False), make_cs(available=True, enabled=True),
               make_cs(available=True, enabled=False, faulted=True), make_cs(available=True, enabled=False, non_adaptive=True)):
      with self.subTest(acc=cs.cruiseState, faulted=cs.accFaulted):
        self.assertFalse(self.compute(cs=cs).show_steer_assist)

  def test_not_steering_only_when_other_control_is_enabled(self):
    self.assertFalse(self.compute(ss=make_ss(enabled=True)).show_steer_assist)
    self.assertFalse(self.compute(cc=make_cc(enabled=True)).show_steer_assist)
    self.assertFalse(self.compute(cc=make_cc(long_active=True)).show_steer_assist)

  def test_no_active_status_with_alert(self):
    self.assertFalse(self.compute(ss=make_ss(alert_size=log.SelfdriveState.AlertSize.mid)).show_steer_assist)

  def test_missing_stale_or_invalid_lateral_data(self):
    for key in LATERAL_LIVE:
      with self.subTest(flag=key):
        self.assertFalse(self.compute(**{key: False}).show_steer_assist)
    with self.subTest(flag="truthy_non_bool"):
      self.assertFalse(self.compute(lateral_alive=1).show_steer_assist)
    with self.subTest(flag="missing_field"):
      self.assertFalse(self.compute(ss=types.SimpleNamespace(enabled=False, alertSize=0)).show_steer_assist)
    with self.subTest(flag="missing_message"):
      state = compute_hud_state(make_cp(), make_cs(available=True), selfdrive_state=None, car_control=make_cc(), **LIVE, **LATERAL_LIVE)
      self.assertFalse(state.show_steer_assist)
      self.assertEqual(state.acc, AccState.READY)

  def test_no_cached_active_state(self):
    self.assertTrue(self.compute().show_steer_assist)
    self.assertFalse(self.compute(cc=make_cc(lat_active=False)).show_steer_assist)
    self.assertFalse(self.compute(lateral_valid=False).show_steer_assist)


class TestPedalState(unittest.TestCase):
  def test_brake_priority(self):
    self.assertEqual(pedal_state_from(True, True), PedalState.BRAKE)
    self.assertEqual(pedal_state_from(True, False), PedalState.GAS)
    self.assertEqual(pedal_state_from(False, True), PedalState.BRAKE)
    self.assertEqual(pedal_state_from(False, False), PedalState.NONE)

  def test_compute(self):
    s = compute_hud_state(make_cp(), make_cs(gas=True), **LIVE)
    self.assertEqual(s.pedal, PedalState.GAS)
    self.assertTrue(s.show_pedal)
    self.assertFalse(compute_hud_state(make_cp(), make_cs(), **LIVE).show_pedal)

  def test_tint(self):
    white = (255, 255, 255, 255)
    self.assertEqual(tint_rgba(white, PedalState.NONE), white)
    self.assertEqual(tint_rgba(white, PedalState.GAS, 1.0), (0, 200, 0, 255))
    self.assertEqual(tint_rgba(white, PedalState.BRAKE, 1.0), (200, 0, 0, 255))
    self.assertEqual(tint_rgba(white, PedalState.UNKNOWN, 1.0), white)


class TestFailClosed(unittest.TestCase):
  def test_freshness_flags(self):
    for key in LIVE:
      with self.subTest(flag=key):
        flags = dict(LIVE, **{key: False})
        self.assertEqual(compute_hud_state(make_cp(), make_cs(gas=True), **flags), HIDDEN)

  def test_non_bool_flags_hidden(self):
    flags: dict = dict(LIVE, alive=1)  # a truthy non-bool must not count as alive
    self.assertEqual(compute_hud_state(make_cp(), make_cs(), **flags), HIDDEN)

  def test_can_errors(self):
    self.assertEqual(compute_hud_state(make_cp(), make_cs(can_valid=False), **LIVE), HIDDEN)
    self.assertEqual(compute_hud_state(make_cp(), make_cs(can_timeout=True), **LIVE), HIDDEN)

  def test_no_car_state(self):
    self.assertEqual(compute_hud_state(make_cp(), None, **LIVE), HIDDEN)

  def test_live_cp_must_match(self):
    self.assertNotEqual(compute_hud_state(make_cp(), make_cs(), **LIVE, live_CP=make_cp()), HIDDEN)
    self.assertEqual(compute_hud_state(make_cp(), make_cs(), **LIVE, live_CP=make_cp("CHRYSLER_PACIFICA_2020")), HIDDEN)

  def test_fault_hides_acc_but_keeps_pedal(self):
    s = compute_hud_state(make_cp(), make_cs(faulted=True, brake=True), **LIVE)
    self.assertFalse(s.show_acc)
    self.assertEqual(s.pedal, PedalState.BRAKE)


if __name__ == "__main__":
  unittest.main()
