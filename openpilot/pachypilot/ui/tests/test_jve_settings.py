import importlib
import re
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

from opendbc.car.chrysler.values import CAR
from opendbc.car.structs import car

KEY = "jvePilot.settings.blindspotHighlight"
ECO_KEY = "jvePilot.settings.accEco"
SELECTION_KEY = "PachyPilotSelectedVehicle"
POLICY_KEYS = {
  "jvePilot.settings.accEco": ["PERSISTENT", "INT", '"1"'],
  "jvePilot.settings.autoFollow": ["PERSISTENT", "BOOL", '"1"'],
  "jvePilot.settings.slowInCurves": ["PERSISTENT", "BOOL", '"1"'],
}
ACTIVATION_KEYS = ("PachyPilotStockAccTest", "PachyPilotLateralTest")


class FakeParams:
  def __init__(self, value=None, default="1"):
    self.value = value
    self.default = default
    self.reads = 0

  def get(self, key):
    assert key == KEY
    self.reads += 1
    if isinstance(self.value, Exception):
      raise self.value
    return self.value

  def get_default_value(self, key):
    assert key == KEY
    return self.default


class FakeEcoParams:
  def __init__(self, value=None, default="1"):
    self.value = value
    self.default = default

  def get(self, key):
    assert key == ECO_KEY
    return self.value

  def get_default_value(self, key):
    assert key == ECO_KEY
    return self.default


class FakeSelectionParams:
  def __init__(self, value=None):
    self.value = value

  def get(self, key):
    assert key == SELECTION_KEY
    return self.value

  def get_default_value(self, key):
    assert key == SELECTION_KEY
    return None


def make_policy_cp(activation_evidence=True, platform=CAR.CHRYSLER_PACIFICA_2019_HYBRID, source=None):
  cp = car.CarParams.new_message()
  cp.carFingerprint = platform
  cp.brand = "chrysler"
  cp.pcmCruise = True
  cp.fingerprintSource = source or (car.CarParams.FingerprintSource.fw if activation_evidence else car.CarParams.FingerprintSource.can)
  if activation_evidence:
    fw = cp.init("carFw", 2)
    fw[0].ecu = car.CarParams.Ecu.eps
    fw[0].fwVersion = b"test EPS"
    fw[1].ecu = car.CarParams.Ecu.fwdRadar
    fw[1].fwVersion = b"test radar"
  return cp.as_reader()


class TestParamRegistration(unittest.TestCase):
  def test_existing_jve_key_is_persistent_bool_default_on(self):
    header = (Path(__file__).parents[3] / "common" / "params_keys.h").read_text()
    entries = re.findall(r'\{"jvePilot\.settings\.blindspotHighlight", \{([^}]*)\}\}', header)
    self.assertEqual(len(entries), 1)
    flags = [part.strip() for part in entries[0].split(",")]
    self.assertEqual(flags, ["PERSISTENT", "BOOL", '"1"'])

  def test_stock_acc_policy_keys_keep_existing_types_and_defaults(self):
    header = (Path(__file__).parents[3] / "common" / "params_keys.h").read_text()
    for key, expected in POLICY_KEYS.items():
      with self.subTest(key=key):
        entries = re.findall(r'\{"' + re.escape(key) + r'", \{([^}]*)\}\}', header)
        self.assertEqual(len(entries), 1)
        self.assertEqual([part.strip() for part in entries[0].split(",")], expected)

  def test_experimental_activation_keys_remain_default_off(self):
    header = (Path(__file__).parents[3] / "common" / "params_keys.h").read_text()
    for key in ACTIVATION_KEYS:
      with self.subTest(key=key):
        entries = re.findall(r'\{"' + re.escape(key) + r'", \{([^}]*)\}\}', header)
        self.assertEqual(len(entries), 1)
        self.assertEqual([part.strip() for part in entries[0].split(",")], ["PERSISTENT", "BOOL", '"0"'])

  def test_vehicle_selection_is_persistent_string_without_a_default_override(self):
    header = (Path(__file__).parents[3] / "common" / "params_keys.h").read_text()
    entries = re.findall(r'\{"' + SELECTION_KEY + r'", \{([^}]*)\}\}', header)
    self.assertEqual(len(entries), 1)
    self.assertEqual([part.strip() for part in entries[0].split(",")], ["PERSISTENT", "STRING"])


class TestStockAccPolicySettings(unittest.TestCase):
  def setUp(self):
    self.modules = mock.patch.dict(sys.modules, {
      "openpilot.common.params": types.SimpleNamespace(Params=mock.Mock()),
      "openpilot.selfdrive.ui.ui_state": types.SimpleNamespace(ui_state=types.SimpleNamespace(params=None)),
    })
    self.modules.start()
    sys.modules.pop("openpilot.pachypilot.ui.jve_settings", None)
    self.settings = importlib.import_module("openpilot.pachypilot.ui.jve_settings")

  def tearDown(self):
    self.modules.stop()
    sys.modules.pop("openpilot.pachypilot.ui.jve_settings", None)

  def test_platform_compatibility_and_activation_evidence_are_independent(self):
    compatible_without_evidence = make_policy_cp(activation_evidence=False)
    eligible = make_policy_cp()
    unsupported = make_policy_cp(platform=CAR.CHRYSLER_PACIFICA_2020)
    for cp in (compatible_without_evidence, eligible):
      with self.subTest(platform=cp.carFingerprint):
        self.assertTrue(self.settings.stock_acc_policy_available(cp))
    self.assertFalse(self.settings.experimental_activation_available(compatible_without_evidence))
    self.assertTrue(self.settings.experimental_activation_available(eligible))
    for cp in (None, unsupported):
      with self.subTest(cp=cp):
        self.assertFalse(self.settings.stock_acc_policy_available(cp))
        self.assertFalse(self.settings.experimental_activation_available(cp))

  def test_vehicle_identification_is_separate_from_feature_status(self):
    automatic = make_policy_cp()
    fixed = make_policy_cp(source=car.CarParams.FingerprintSource.fixed)
    unsupported = make_policy_cp(platform=CAR.CHRYSLER_PACIFICA_2020)
    mock_cp = make_policy_cp(activation_evidence=False, platform="MOCK")

    self.assertEqual(self.settings.vehicle_status(None)[0], self.settings.VEHICLE_NOT_DETECTED_TITLE)
    self.assertEqual(self.settings.vehicle_status(mock_cp)[0], self.settings.VEHICLE_NOT_RECOGNIZED_TITLE)
    self.assertEqual(self.settings.vehicle_status(automatic)[0], "Vehicle: Pacifica Hybrid (fw)")
    self.assertIn("native automatic result", self.settings.vehicle_status(automatic)[1])
    self.assertNotIn("manual selection", self.settings.vehicle_status(automatic)[1])
    self.assertEqual(self.settings.vehicle_status(fixed)[0], "Vehicle: Pacifica Hybrid (fixed)")
    self.assertIn("fixed/manual platform source", self.settings.vehicle_status(fixed)[1])
    self.assertEqual(self.settings.vehicle_status(unsupported)[0], "Vehicle: CHRYSLER_PACIFICA_2020 (fw)")

    self.assertEqual(self.settings.feature_status(None)[0], self.settings.FEATURE_NOT_DETECTED_TITLE)
    self.assertEqual(self.settings.feature_status(mock_cp)[0], self.settings.FEATURE_UNAVAILABLE_TITLE)
    self.assertEqual(self.settings.feature_status(automatic)[0], self.settings.FEATURE_AVAILABLE_TITLE)
    self.assertEqual(self.settings.feature_status(make_policy_cp(activation_evidence=False))[0], self.settings.FEATURE_UNAVAILABLE_TITLE)
    self.assertIn("Native activation evidence", self.settings.feature_status(make_policy_cp(activation_evidence=False))[1])
    self.assertIn("not compatible", self.settings.feature_status(unsupported)[1])

  def test_policy_and_activation_control_gating(self):
    eligible = make_policy_cp()
    compatible_without_evidence = make_policy_cp(activation_evidence=False)
    unsupported = make_policy_cp(platform=CAR.CHRYSLER_PACIFICA_2020)
    for cp, offroad, expected in (
      (None, True, False),
      (eligible, True, True),
      (eligible, False, False),
      (compatible_without_evidence, True, True),
      (unsupported, True, False),
    ):
      with self.subTest(cp=cp, offroad=offroad):
        self.assertEqual(self.settings.vehicle_settings_enabled(cp, offroad), expected)
    for cp, offroad, expected in (
      (None, True, False),
      (eligible, True, True),
      (eligible, False, False),
      (compatible_without_evidence, True, False),
      (unsupported, True, False),
    ):
      with self.subTest(cp=cp, offroad=offroad):
        self.assertEqual(self.settings.experimental_settings_enabled(cp, offroad), expected)

  def test_disabled_setting_descriptions_explain_platform_and_evidence_guards(self):
    undetected = self.settings.setting_description("Test setting.", None)
    unsupported = self.settings.setting_description("Test setting.", make_policy_cp(platform=CAR.CHRYSLER_PACIFICA_2020))
    evidence_required = self.settings.setting_description("Test setting.", make_policy_cp(activation_evidence=False), activation=True)
    policy_available = self.settings.setting_description("Test setting.", make_policy_cp(activation_evidence=False))
    eligible = self.settings.setting_description("Test setting.", make_policy_cp(), activation=True)
    self.assertIn("Start the car once", undetected)
    self.assertIn("unavailable on the identified vehicle", unsupported)
    self.assertIn("native activation evidence", evidence_required)
    self.assertNotIn("native activation evidence", policy_available)
    self.assertNotIn("Start the car once", eligible)
    for description in (undetected, unsupported, evidence_required, policy_available, eligible):
      self.assertIn("applies on your next drive", description)

  def test_vehicle_selection_defaults_and_canonical_stored_value(self):
    self.assertEqual(self.settings.VEHICLE_SELECTION_OPTIONS, ("Auto detect", "Pacifica Hybrid"))
    for value in (None, "", "unknown"):
      with self.subTest(value=value):
        params = FakeSelectionParams(value)
        self.assertEqual(self.settings.selected_vehicle_index(params), 0)
    params = FakeSelectionParams(CAR.CHRYSLER_PACIFICA_2019_HYBRID.value)
    self.assertEqual(self.settings.selected_vehicle_index(params), 1)
    self.assertEqual(self.settings.selected_vehicle_value(0), "")
    self.assertEqual(self.settings.selected_vehicle_value(1), CAR.CHRYSLER_PACIFICA_2019_HYBRID.value)
    self.assertIsNone(self.settings.selected_vehicle_value(2))

  def test_acc_eco_persisted_values_and_default(self):
    for value in (0, 1, 2, "0", "1", "2"):
      with self.subTest(value=value):
        self.assertEqual(self.settings.read_acc_eco(FakeEcoParams(value=value)), int(value))
    for value in (None, 3, -1, "bad", True):
      with self.subTest(fallback=value):
        self.assertEqual(self.settings.read_acc_eco(FakeEcoParams(value=value)), 1)


class TestDisplayPreferences(unittest.TestCase):
  def setUp(self):
    self.params_module = types.SimpleNamespace(Params=mock.Mock(side_effect=AssertionError("shared UI params should be used")))
    self.ui_state_module = types.SimpleNamespace(ui_state=types.SimpleNamespace(params=None))
    self.modules = mock.patch.dict(sys.modules, {
      "openpilot.common.params": self.params_module,
      "openpilot.selfdrive.ui.ui_state": self.ui_state_module,
    })
    self.modules.start()
    sys.modules.pop("openpilot.pachypilot.ui.jve_settings", None)
    self.settings = importlib.import_module("openpilot.pachypilot.ui.jve_settings")

  def tearDown(self):
    self.modules.stop()
    sys.modules.pop("openpilot.pachypilot.ui.jve_settings", None)

  def test_unset_uses_declared_default_on(self):
    self.assertTrue(self.settings.read_blindspot_highlight(FakeParams(value=None, default="1")))

  def test_unset_without_registry_default_is_still_on(self):
    self.assertTrue(self.settings.read_blindspot_highlight(FakeParams(value=None, default=None)))

  def test_explicit_values(self):
    self.assertTrue(self.settings.read_blindspot_highlight(FakeParams(value=True, default=False)))
    self.assertFalse(self.settings.read_blindspot_highlight(FakeParams(value=False, default=True)))
    self.assertTrue(self.settings.read_blindspot_highlight(FakeParams(value="1", default="0")))
    self.assertFalse(self.settings.read_blindspot_highlight(FakeParams(value="0", default="1")))
    self.assertFalse(self.settings.read_blindspot_highlight(FakeParams(value=None, default="0")))
    self.assertFalse(self.settings.read_blindspot_highlight(FakeParams(value=None, default=False)))

  def test_refresh_uses_shared_params_and_caches(self):
    params = FakeParams(value="1")
    self.ui_state_module.ui_state.params = params
    prefs = self.settings.DisplayPreferences(refresh_period=1.0)
    with mock.patch.object(self.settings.time, "monotonic", side_effect=(10.0, 10.5, 11.1)):
      prefs.refresh()
      self.assertTrue(prefs.blindspot_highlight)
      params.value = "0"
      prefs.refresh()  # cached
      self.assertTrue(prefs.blindspot_highlight)
      prefs.refresh()  # period elapsed
      self.assertFalse(prefs.blindspot_highlight)
    self.assertEqual(params.reads, 2)

  def test_read_error_keeps_previous_preference(self):
    params = FakeParams(value="0")
    self.ui_state_module.ui_state.params = params
    prefs = self.settings.DisplayPreferences(refresh_period=0.0)
    prefs.refresh()
    self.assertFalse(prefs.blindspot_highlight)
    params.value = RuntimeError("read failed")
    prefs.refresh()
    self.assertFalse(prefs.blindspot_highlight)
    params.value = "1"
    prefs.refresh()
    self.assertTrue(prefs.blindspot_highlight)


if __name__ == "__main__":
  unittest.main()
