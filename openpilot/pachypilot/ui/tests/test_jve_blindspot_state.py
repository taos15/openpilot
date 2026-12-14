import unittest

import numpy as np

from opendbc.car.chrysler.values import ChryslerFlags
from opendbc.car.structs import car
from openpilot.pachypilot.ui.jve_blindspot_state import (
  NONE, BlindspotState, compute_blindspot_state, has_bsm, highlight_max_distance, lane_line_ok, model_inputs_ok, polygon_ok, rect_ok,
  transform_ok,
)


def make_cp(fingerprint="CHRYSLER_PACIFICA_2019_HYBRID", bsm=True):
  cp = car.CarParams.new_message()
  cp.carFingerprint = fingerprint
  cp.brand = "chrysler"
  cp.pcmCruise = True
  cp.openpilotLongitudinalControl = False
  cp.flags = ChryslerFlags.HAS_BSM.value if bsm else 0
  return cp.as_reader()


def make_cs(left=False, right=False, can_valid=True, can_timeout=False):
  cs = car.CarState.new_message()
  cs.leftBlindspot = left
  cs.rightBlindspot = right
  cs.canValid = can_valid
  cs.canTimeout = can_timeout
  return cs.as_reader()


LIVE = {"started": True, "received": True, "alive": True, "valid": True}


class TestBlindspotState(unittest.TestCase):
  def test_sides(self):
    for left in (False, True):
      for right in (False, True):
        with self.subTest(left=left, right=right):
          self.assertEqual(compute_blindspot_state(make_cp(), make_cs(left, right), **LIVE), BlindspotState(left, right))

  def test_requires_bsm_flag(self):
    self.assertTrue(has_bsm(make_cp()))
    self.assertFalse(has_bsm(make_cp(bsm=False)))
    self.assertFalse(has_bsm(None))
    self.assertEqual(compute_blindspot_state(make_cp(bsm=False), make_cs(True, True), **LIVE), NONE)

  def test_platform_gate(self):
    for fp in ("CHRYSLER_PACIFICA_2020", "JEEP_GRAND_CHEROKEE_2019", "RAM_1500_5TH_GEN"):
      with self.subTest(fp=fp):
        self.assertEqual(compute_blindspot_state(make_cp(fp), make_cs(True, True), **LIVE), NONE)
    self.assertEqual(compute_blindspot_state(None, make_cs(True, True), **LIVE), NONE)

  def test_fail_closed_freshness(self):
    for key in LIVE:
      with self.subTest(flag=key):
        self.assertEqual(compute_blindspot_state(make_cp(), make_cs(True, True), **dict(LIVE, **{key: False})), NONE)
    self.assertEqual(compute_blindspot_state(make_cp(), None, **LIVE), NONE)

  def test_fail_closed_can(self):
    self.assertEqual(compute_blindspot_state(make_cp(), make_cs(True, True, can_valid=False), **LIVE), NONE)
    self.assertEqual(compute_blindspot_state(make_cp(), make_cs(True, True, can_timeout=True), **LIVE), NONE)

  def test_live_cp_must_agree(self):
    self.assertEqual(compute_blindspot_state(make_cp(), make_cs(True), **LIVE, live_CP=make_cp()), BlindspotState(True, False))
    self.assertEqual(compute_blindspot_state(make_cp(), make_cs(True), **LIVE, live_CP=make_cp(bsm=False)), NONE)
    self.assertEqual(compute_blindspot_state(make_cp(), make_cs(True), **LIVE, live_CP=make_cp("CHRYSLER_PACIFICA_2020")), NONE)


class TestHighlightDistance(unittest.TestCase):
  def test_no_path(self):
    self.assertEqual(highlight_max_distance(np.empty(0), False, 0.0), 0.0)

  def test_clipped_like_path(self):
    self.assertEqual(highlight_max_distance(np.array([0.0, 5.0]), False, 0.0), 10.0)
    self.assertEqual(highlight_max_distance(np.array([0.0, 200.0]), False, 0.0), 100.0)
    self.assertEqual(highlight_max_distance(np.array([0.0, 60.0]), False, 0.0), 60.0)

  def test_lead_shortens(self):
    # lead at 20 m -> 40 - min(14, 10) = 30 m, matching jvePilot / stock path
    self.assertAlmostEqual(highlight_max_distance(np.array([0.0, 100.0]), True, 20.0), 30.0)


  def test_non_finite_path_draws_nothing(self):
    for bad in (np.nan, np.inf, -np.inf):
      with self.subTest(bad=bad):
        self.assertEqual(highlight_max_distance(np.array([0.0, 50.0, bad]), False, 0.0), 0.0)
        self.assertEqual(highlight_max_distance(np.array([0.0, bad, 50.0]), False, 0.0), 0.0)
    self.assertEqual(highlight_max_distance(np.zeros((2, 2)), False, 0.0), 0.0)

  def test_bad_lead_draws_nothing(self):
    path = np.array([0.0, 100.0])
    for bad in (np.nan, np.inf, -np.inf, -1.0, None, "x"):
      with self.subTest(bad=bad):
        self.assertEqual(highlight_max_distance(path, True, bad), 0.0)
    # lead.present must be a real bool
    not_bools: list = [1, None]
    for present in not_bools:
      self.assertEqual(highlight_max_distance(path, present, 20.0), 0.0)
    # no lead: dRel is not read, so a junk value there doesn't matter
    self.assertEqual(highlight_max_distance(path, False, np.nan), 100.0)


def good_line():
  xs = np.linspace(0, 100, 33, dtype=np.float32)
  return np.column_stack((xs, np.full_like(xs, -1.8), np.full_like(xs, 1.2)))


class TestGeometryChecks(unittest.TestCase):
  def test_lane_line(self):
    self.assertTrue(lane_line_ok(good_line()))
    for name, mutate in (("nan x", lambda ln: ln.__setitem__((5, 0), np.nan)),
                         ("nan y", lambda ln: ln.__setitem__((5, 1), np.nan)),
                         ("inf z", lambda ln: ln.__setitem__((5, 2), np.inf)),
                         ("x goes back", lambda ln: ln.__setitem__((5, 0), -3.0))):
      with self.subTest(name=name):
        ln = good_line()
        mutate(ln)
        self.assertFalse(lane_line_ok(ln))
    self.assertFalse(lane_line_ok(np.empty((0, 3))))
    self.assertFalse(lane_line_ok(good_line()[:1]))
    self.assertFalse(lane_line_ok(good_line()[:, :2]))

  def test_transform(self):
    t = np.array([[500, 600, 0], [300, 0, 600], [1, 0, 0]], dtype=np.float32)
    self.assertTrue(transform_ok(t))
    self.assertFalse(transform_ok(np.zeros((3, 3))))  # stock initial transform before calibration
    bad = t.copy()
    bad[1, 1] = np.nan
    self.assertFalse(transform_ok(bad))
    self.assertFalse(transform_ok(np.eye(2)))

  def test_rect(self):
    self.assertTrue(rect_ok(0, 0, 100, 50))
    for args in ((0, 0, 0, 50), (0, 0, 100, -1), (np.nan, 0, 100, 50), (0, 0, np.inf, 50), (0, None, 100, 50)):
      with self.subTest(args=args):
        self.assertFalse(rect_ok(*args))

  def test_polygon(self):
    self.assertTrue(polygon_ok(np.array([[0, 0], [1, 0], [1, 1]], dtype=np.float32)))
    self.assertFalse(polygon_ok(np.array([[0, 0], [1, 0]], dtype=np.float32)))
    self.assertFalse(polygon_ok(np.array([[0, 0], [1, np.nan], [1, 1]], dtype=np.float32)))
    self.assertFalse(polygon_ok(np.empty((0, 2))))


class TestModelInputs(unittest.TestCase):
  OK = {"started": True, "model_received": True, "model_alive": True, "model_valid": True,
        "calib_received": True, "calib_valid": True, "calibrated": True}

  def test_all_ok(self):
    self.assertTrue(model_inputs_ok(**self.OK))

  def test_each_flag_fails_closed(self):
    for key in self.OK:
      for bad in (False, None, 1):
        with self.subTest(flag=key, value=bad):
          flags: dict = dict(self.OK, **{key: bad})
          self.assertFalse(model_inputs_ok(**flags))


if __name__ == "__main__":
  unittest.main()
