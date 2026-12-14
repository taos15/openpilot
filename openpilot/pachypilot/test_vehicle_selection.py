import unittest
from unittest.mock import patch

from openpilot.pachypilot.vehicle_selection import SELECTED_VEHICLE_PARAM, get_selected_vehicle


class FakeParams:
  def __init__(self, value):
    self.value = value
    self.requested_key = None

  def get(self, key):
    self.requested_key = key
    return self.value


class TestVehicleSelection(unittest.TestCase):
  def test_unset_and_empty_values_use_auto_detection(self):
    for value in (None, "", "   "):
      with self.subTest(value=value):
        params = FakeParams(value)
        self.assertIsNone(get_selected_vehicle(params, {"CHRYSLER_PACIFICA_2019_HYBRID"}))
        self.assertEqual(params.requested_key, SELECTED_VEHICLE_PARAM)

  def test_manual_selection_uses_canonical_platform_id(self):
    selected = get_selected_vehicle(FakeParams("  CHRYSLER_PACIFICA_2019_HYBRID  "),
                                    {"CHRYSLER_PACIFICA_2019_HYBRID"})
    self.assertEqual(selected, "CHRYSLER_PACIFICA_2019_HYBRID")

  @patch("openpilot.pachypilot.vehicle_selection.cloudlog.warning")
  def test_unknown_platform_falls_back_to_auto_detection(self, warning):
    self.assertIsNone(get_selected_vehicle(FakeParams("Pacifica"), {"CHRYSLER_PACIFICA_2019_HYBRID"}))
    warning.assert_called_once()


if __name__ == "__main__":
  unittest.main()
