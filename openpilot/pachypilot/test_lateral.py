import unittest

from opendbc.car.car_helpers import interfaces
from opendbc.car.chrysler.values import CAR
from openpilot.pachypilot.lateral import apply_jve_lateral_tune


class TestJveLateralTune(unittest.TestCase):
  def test_only_lateral_tune_changes(self):
    platform = CAR.CHRYSLER_PACIFICA_2019_HYBRID
    cp = interfaces[platform].get_non_essential_params(platform)
    baseline = cp.to_dict()
    self.assertEqual(cp.lateralTuning.which(), "pid")

    apply_jve_lateral_tune(cp)

    self.assertEqual(cp.lateralTuning.which(), "torque")
    configured = cp.to_dict()
    self.assertEqual({key for key in baseline if baseline[key] != configured[key]}, {"lateralTuning"})

  def test_excluded_configs_unchanged(self):
    hybrid = CAR.CHRYSLER_PACIFICA_2019_HYBRID
    for platform, fields in (
      (hybrid, {"passive": True}),
      (hybrid, {"dashcamOnly": True}),
      (hybrid, {"pcmCruise": False}),
      (hybrid, {"openpilotLongitudinalControl": True}),
      (CAR.CHRYSLER_PACIFICA_2020, {}),
    ):
      with self.subTest(platform=platform, fields=fields):
        cp = interfaces[platform].get_non_essential_params(platform)
        for name, value in fields.items():
          setattr(cp, name, value)
        baseline = cp.to_dict()
        apply_jve_lateral_tune(cp)
        self.assertEqual(cp.to_dict(), baseline)
