import os
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from opendbc.car.car_helpers import fingerprint
from opendbc.car.structs import CarParams
from opendbc.car.vin import VIN_UNKNOWN

PLATFORM_A = "CHRYSLER_PACIFICA_2018_HYBRID"
PLATFORM_B = "CHRYSLER_PACIFICA_2019_HYBRID"


class TestVehicleSelection(unittest.TestCase):
  def run_fingerprint(self, *, selected_vehicle=None, cached_params=None, can_candidate=PLATFORM_A,
                      exact_fw_match=True, fw_candidates=frozenset({PLATFORM_A}), env=None):
    get_vin = Mock(return_value=(-1, -1, VIN_UNKNOWN))
    get_fw_versions = Mock(return_value=["fresh firmware"])
    with (patch.dict(os.environ, env or {}, clear=True),
          patch("opendbc.car.car_helpers.get_vin", get_vin),
          patch("opendbc.car.car_helpers.get_present_ecus", Mock(return_value=set())),
          patch("opendbc.car.car_helpers.get_fw_versions_ordered", get_fw_versions),
          patch("opendbc.car.car_helpers.match_fw_to_car", Mock(return_value=(exact_fw_match, set(fw_candidates)))),
          patch("opendbc.car.car_helpers.can_fingerprint", Mock(return_value=(can_candidate, {})))):
      result = fingerprint(Mock(return_value=[]), Mock(), Mock(), cached_params, selected_vehicle)
    return result, get_vin, get_fw_versions

  def cached_params(self):
    return SimpleNamespace(brand="chrysler", carFw=["cached firmware"], carVin="cached VIN")

  def test_exact_fw_candidate_set_disambiguates_unresolved_auto_detection(self):
    result, _, _ = self.run_fingerprint(selected_vehicle=PLATFORM_B, can_candidate=None,
                                        fw_candidates={PLATFORM_A, PLATFORM_B})
    self.assertEqual(result[0], PLATFORM_B)
    self.assertEqual(result[4], CarParams.FingerprintSource.fixed)
    self.assertTrue(result[5])

  def test_manual_selection_cannot_override_different_can_vehicle(self):
    result, _, _ = self.run_fingerprint(selected_vehicle=PLATFORM_B, can_candidate=PLATFORM_A,
                                        fw_candidates={PLATFORM_A, PLATFORM_B})
    self.assertEqual(result[0], PLATFORM_A)
    self.assertEqual(result[4], CarParams.FingerprintSource.can)
    self.assertTrue(result[5])

  def test_same_unique_exact_fw_match_keeps_native_source(self):
    result, _, _ = self.run_fingerprint(selected_vehicle=PLATFORM_A, fw_candidates={PLATFORM_A})
    self.assertEqual(result[0], PLATFORM_A)
    self.assertEqual(result[4], CarParams.FingerprintSource.fw)
    self.assertTrue(result[5])

  def test_same_can_match_keeps_native_source(self):
    result, _, _ = self.run_fingerprint(selected_vehicle=PLATFORM_A, can_candidate=PLATFORM_A,
                                        fw_candidates={PLATFORM_A, PLATFORM_B})
    self.assertEqual(result[0], PLATFORM_A)
    self.assertEqual(result[4], CarParams.FingerprintSource.can)
    self.assertTrue(result[5])

  def test_fuzzy_fw_evidence_does_not_apply_manual_selection(self):
    result, _, _ = self.run_fingerprint(selected_vehicle=PLATFORM_B, exact_fw_match=False,
                                        fw_candidates={PLATFORM_A, PLATFORM_B})
    self.assertEqual(result[0], PLATFORM_A)
    self.assertEqual(result[4], CarParams.FingerprintSource.can)
    self.assertTrue(result[5])

  def test_manual_selection_not_in_fw_candidates_retains_auto_vehicle(self):
    result, _, _ = self.run_fingerprint(selected_vehicle=PLATFORM_B, fw_candidates={PLATFORM_A})
    self.assertEqual(result[0], PLATFORM_A)
    self.assertEqual(result[4], CarParams.FingerprintSource.fw)
    self.assertTrue(result[5])

  def test_uncorroborated_manual_selection_retains_no_match(self):
    result, _, _ = self.run_fingerprint(selected_vehicle=PLATFORM_B, can_candidate=None, fw_candidates=set())
    self.assertIsNone(result[0])
    self.assertEqual(result[4], CarParams.FingerprintSource.can)

  def test_unknown_manual_selection_retains_auto_vehicle(self):
    result, _, _ = self.run_fingerprint(selected_vehicle="NOT_A_PLATFORM", fw_candidates={PLATFORM_A})
    self.assertEqual(result[0], PLATFORM_A)
    self.assertEqual(result[4], CarParams.FingerprintSource.fw)

  def test_manual_selection_bypasses_cached_evidence(self):
    result, get_vin, get_fw_versions = self.run_fingerprint(selected_vehicle=PLATFORM_B,
                                                             cached_params=self.cached_params(), can_candidate=None,
                                                             fw_candidates={PLATFORM_A, PLATFORM_B})
    get_vin.assert_called_once()
    get_fw_versions.assert_called_once()
    self.assertEqual(result[0], PLATFORM_B)
    self.assertEqual(result[3], ["fresh firmware"])

  def test_auto_detection_keeps_cached_evidence(self):
    result, get_vin, get_fw_versions = self.run_fingerprint(cached_params=self.cached_params())
    get_vin.assert_not_called()
    get_fw_versions.assert_not_called()
    self.assertEqual(result[0], PLATFORM_A)
    self.assertEqual(result[3], ["cached firmware"])

  def test_fixed_fingerprint_environment_keeps_precedence(self):
    result, _, _ = self.run_fingerprint(selected_vehicle=PLATFORM_B, fw_candidates={PLATFORM_B},
                                        env={"FINGERPRINT": PLATFORM_A})
    self.assertEqual(result[0], PLATFORM_A)
    self.assertEqual(result[4], CarParams.FingerprintSource.fixed)

  def test_skip_fw_query_environment_does_not_corroborate_manual_selection(self):
    result, get_vin, get_fw_versions = self.run_fingerprint(selected_vehicle=PLATFORM_B, fw_candidates={PLATFORM_B},
                                                             env={"SKIP_FW_QUERY": "1"})
    get_vin.assert_not_called()
    get_fw_versions.assert_not_called()
    self.assertEqual(result[0], PLATFORM_A)
    self.assertEqual(result[4], CarParams.FingerprintSource.can)


if __name__ == "__main__":
  unittest.main()
