import importlib
import sys
import types
import unittest
from collections.abc import Callable
from pathlib import Path
from typing import cast
from unittest import mock

from opendbc.car.chrysler.values import CAR
from opendbc.car.structs import car
from openpilot.pachypilot.cruise.settings import AUTO_FOLLOW_PARAM, CURVE_PARAM, ECO_PARAM, STOCK_ACC_TEST_PARAM
from openpilot.pachypilot.lateral_authority import LATERAL_TEST_PARAM
from openpilot.pachypilot.ui.tests.test_jve_settings import make_policy_cp

BLINDSPOT_HIGHLIGHT_PARAM = "jvePilot.settings.blindspotHighlight"
SELECTION_KEY = "PachyPilotSelectedVehicle"


class FakeParams:
  DEFAULTS = {
    STOCK_ACC_TEST_PARAM: False,
    LATERAL_TEST_PARAM: False,
    AUTO_FOLLOW_PARAM: True,
    CURVE_PARAM: True,
    ECO_PARAM: 1,
    BLINDSPOT_HIGHLIGHT_PARAM: True,
    SELECTION_KEY: "",
  }

  def __init__(self):
    self.values = {}

  def get_bool(self, key):
    return self.values.get(key, self.DEFAULTS.get(key, False))

  def get(self, key):
    return self.values.get(key)

  def get_default_value(self, key):
    return self.DEFAULTS.get(key)

  def put_bool(self, key, value, block=False):
    self.values[key] = value

  def put(self, key, value, block=False):
    self.values[key] = value


class FakeUIState:
  def __init__(self):
    self.CP = None
    self.started = False
    self.params = FakeParams()

  def is_offroad(self):
    return not self.started

  def add_offroad_transition_callback(self, callback):
    pass


class FakeAction:
  def __init__(self, initial_state=False, enabled=True, selected_index=0):
    self.state = initial_state
    self.selected_button = selected_index
    self._enabled = enabled

  def set_enabled(self, enabled):
    self._enabled = enabled

  @property
  def enabled(self):
    return self._enabled() if callable(self._enabled) else self._enabled

  def set_state(self, state):
    self.state = state

  def set_selected_button(self, index):
    self.selected_button = index


class FakeItem:
  buttons: list
  callback: Callable | None

  def __init__(self, title="", description=None, action_item=None, **_kwargs):
    self._title = title
    self._description = description
    self.action_item = action_item
    self._enabled = True
    self.visible = True

  @property
  def title(self):
    return self._title() if callable(self._title) else self._title

  @property
  def description(self):
    return self._description() if callable(self._description) else self._description

  @property
  def is_visible(self):
    return self.visible() if callable(self.visible) else self.visible

  def set_visible(self, visible):
    self.visible = visible

  def set_enabled(self, enabled):
    self._enabled = enabled

  @property
  def enabled(self):
    return self._enabled() if callable(self._enabled) else self._enabled

  def show_event(self):
    pass


class FakeWidget:
  def show_event(self):
    pass


class FakeScroller(FakeWidget):
  def __init__(self, items, **_kwargs):
    self.items = items

  def render(self, rect):
    pass


class FakeNavScroller(FakeWidget):
  def __init__(self):
    self._scroller = types.SimpleNamespace(add_widgets=self._add_widgets, items=[])

  def _add_widgets(self, items):
    self._scroller.items.extend(items)

  def _update_state(self):
    pass


class FakeParamControl(FakeItem):
  def __init__(self, title, param, **kwargs):
    super().__init__(title, kwargs.get("description"))
    self.param = param
    self.params = FakeParams()

  def set_checked(self, checked):
    self.checked = checked

  def refresh(self):
    self.set_checked(self.params.get_bool(self.param))


class FakeMultiParamControl(FakeParamControl):
  def __init__(self, title, param, options, **kwargs):
    super().__init__(title, param, **kwargs)
    self.options = options
    self.checked = self.params.get_bool(param)
    self._load_value()

  def _load_value(self):
    self.value = self.options[self.params.get(self.param) or 0]


class FakeMultiToggle(FakeItem):
  def __init__(self, title, options, select_callback=None, **kwargs):
    super().__init__(title, kwargs.get("description"))
    self.options = options
    self.select_callback = select_callback
    self.value = options[0]

  def set_value(self, value):
    self.value = value

  def get_value(self):
    return self.value

  def select(self, option):
    self.value = option
    if self.select_callback is not None:
      self.select_callback(option)


class FakeGreyButton(FakeParamControl):
  def __init__(self, title, value, **kwargs):
    super().__init__(title, "", **kwargs)
    self.value = value

  def get_value(self):
    return self.value

  def set_value(self, value):
    self.value = value


def fake_toggle_item(title, description, initial_state=False, callback=None, icon="", enabled=True):
  return FakeItem(title, description, FakeAction(initial_state, enabled))


def fake_multiple_button_item(title, description, buttons, selected_index, callback=None, **kwargs):
  item = FakeItem(title, description, FakeAction(selected_index=selected_index))
  item.buttons = buttons
  item.callback = callback
  return item


class TestPachyPilotPanels(unittest.TestCase):
  def setUp(self):
    self.ui_state = FakeUIState()
    modules = {
      "openpilot.common.params": types.SimpleNamespace(Params=FakeParams),
      "openpilot.selfdrive.ui.ui_state": types.SimpleNamespace(ui_state=self.ui_state),
      "openpilot.system.ui.lib.multilang": types.SimpleNamespace(tr=lambda text: text),
      "openpilot.system.ui.widgets": types.SimpleNamespace(Widget=FakeWidget),
      "openpilot.system.ui.widgets.list_view": types.SimpleNamespace(
        ListItem=FakeItem, toggle_item=fake_toggle_item, multiple_button_item=fake_multiple_button_item,
      ),
      "openpilot.system.ui.widgets.scroller_tici": types.SimpleNamespace(Scroller=FakeScroller),
      "openpilot.system.ui.widgets.scroller": types.SimpleNamespace(NavScroller=FakeNavScroller),
      "openpilot.selfdrive.ui.mici.widgets.button": types.SimpleNamespace(
        BigParamControl=FakeParamControl, BigMultiParamToggle=FakeMultiParamControl,
        BigMultiToggle=FakeMultiToggle, GreyBigButton=FakeGreyButton,
      ),
    }
    self.module_names = (
      "openpilot.pachypilot.ui.jve_settings",
      "openpilot.pachypilot.ui.pachypilot_settings",
      "openpilot.pachypilot.ui.pachypilot_settings_mici",
    )
    for name in self.module_names:
      sys.modules.pop(name, None)
    self.modules = mock.patch.dict(sys.modules, modules)
    self.modules.start()
    self.full_module = importlib.import_module("openpilot.pachypilot.ui.pachypilot_settings")
    self.mici_module = importlib.import_module("openpilot.pachypilot.ui.pachypilot_settings_mici")
    self.full = self.full_module.PachyPilotLayout()
    self.mici = self.mici_module.PachyPilotLayoutMici()

  def tearDown(self):
    self.modules.stop()
    for name in self.module_names:
      sys.modules.pop(name, None)

  def test_full_size_fresh_install_keeps_every_control_visible(self):
    self.assertEqual(self.full._status.title, "Vehicle: not detected yet")
    self.assertEqual(self.full._feature_status.title, "Experimental activation: not available yet")
    self.assertEqual(set(self.full._vehicle_toggles), {STOCK_ACC_TEST_PARAM, AUTO_FOLLOW_PARAM, CURVE_PARAM, LATERAL_TEST_PARAM})
    for item in (*self.full._vehicle_toggles.values(), self.full._acc_eco, self.full._vehicle_selection, self.full._blindspot):
      self.assertTrue(item.is_visible)
    for item in (*self.full._vehicle_toggles.values(), self.full._acc_eco):
      self.assertFalse(item.action_item.enabled)
    self.assertTrue(self.full._vehicle_selection.action_item.enabled)
    self.assertTrue(self.full._blindspot.action_item.enabled)
    self.assertEqual(self.full._vehicle_selection.action_item.selected_button, 0)
    self.assertIn("Start the car once", self.full._vehicle_toggles[STOCK_ACC_TEST_PARAM].description)

  def test_full_size_policy_preferences_do_not_require_activation_evidence(self):
    self.ui_state.CP = make_policy_cp(activation_evidence=False)
    for param in (STOCK_ACC_TEST_PARAM, LATERAL_TEST_PARAM):
      self.assertFalse(self.full._vehicle_toggles[param].action_item.enabled)
      self.assertIn("native activation evidence", self.full._vehicle_toggles[param].description)
    for param in (AUTO_FOLLOW_PARAM, CURVE_PARAM):
      self.assertTrue(self.full._vehicle_toggles[param].action_item.enabled)
    self.assertTrue(self.full._acc_eco.action_item.enabled)
    self.assertEqual(self.full._status.title, "Vehicle: Pacifica Hybrid (can)")
    self.assertEqual(self.full._feature_status.title, "Experimental activation: unavailable")
    self.assertIn("policy preferences can be changed", self.full._feature_status.description)

    self.ui_state.CP = make_policy_cp()
    for item in (*self.full._vehicle_toggles.values(), self.full._acc_eco):
      self.assertTrue(item.action_item.enabled)
    self.assertEqual(self.full._feature_status.title, "Experimental activation: available")
    self.ui_state.started = True
    for item in (*self.full._vehicle_toggles.values(), self.full._acc_eco, self.full._vehicle_selection):
      self.assertFalse(item.action_item.enabled)

  def test_full_size_callbacks_enforce_split_gates(self):
    self.ui_state.CP = make_policy_cp(activation_evidence=False)
    self.full._set_vehicle_toggle(True, STOCK_ACC_TEST_PARAM)
    self.assertFalse(self.full._params.get_bool(STOCK_ACC_TEST_PARAM))
    self.full._set_vehicle_toggle(False, AUTO_FOLLOW_PARAM)
    self.assertFalse(self.full._params.get_bool(AUTO_FOLLOW_PARAM))
    self.full._set_acc_eco(2)
    self.assertEqual(self.full._params.get(ECO_PARAM), 2)

    self.ui_state.CP = make_policy_cp()
    self.ui_state.started = True
    self.full._set_vehicle_toggle(True, STOCK_ACC_TEST_PARAM)
    self.assertFalse(self.full._params.get_bool(STOCK_ACC_TEST_PARAM))
    self.full._set_vehicle_toggle(True, AUTO_FOLLOW_PARAM)
    self.assertFalse(self.full._params.get_bool(AUTO_FOLLOW_PARAM))
    self.ui_state.started = False
    self.full._set_vehicle_toggle(True, STOCK_ACC_TEST_PARAM)
    self.assertTrue(self.full._params.get_bool(STOCK_ACC_TEST_PARAM))

  def test_full_size_selection_persists_canonical_value_only_offroad(self):
    self.assertEqual(self.full._params.get(SELECTION_KEY), None)
    self.full._set_selected_vehicle(1)
    self.assertEqual(self.full._params.get(SELECTION_KEY), CAR.CHRYSLER_PACIFICA_2019_HYBRID.value)
    self.full._refresh_values()
    self.assertEqual(self.full._vehicle_selection.action_item.selected_button, 1)
    self.full._set_selected_vehicle(0)
    self.assertEqual(self.full._params.get(SELECTION_KEY), "")

    self.ui_state.started = True
    self.full._set_selected_vehicle(1)
    self.assertEqual(self.full._params.get(SELECTION_KEY), "")
    self.full._set_selected_vehicle(2)
    self.assertEqual(self.full._params.get(SELECTION_KEY), "")
    self.assertIn("next vehicle startup", self.full._vehicle_selection.description)
    self.assertIn("native vehicle evidence", self.full._vehicle_selection.description)

  def test_selection_request_does_not_override_native_status_display(self):
    self.full._params.put(SELECTION_KEY, CAR.CHRYSLER_PACIFICA_2019_HYBRID.value)
    self.ui_state.CP = make_policy_cp()
    self.assertEqual(self.full._status.title, "Vehicle: Pacifica Hybrid (fw)")
    self.assertNotIn("manual selection", self.full._status.description)

    self.ui_state.CP = make_policy_cp(activation_evidence=False, platform="MOCK")
    self.assertEqual(self.full._status.title, "Vehicle: not recognized")
    self.assertEqual(self.full._feature_status.title, "Experimental activation: unavailable")

    self.ui_state.CP = make_policy_cp(source=car.CarParams.FingerprintSource.fixed)
    self.assertEqual(self.full._status.title, "Vehicle: Pacifica Hybrid (fixed)")
    self.assertIn("fixed/manual platform source", self.full._status.description)
    self.assertNotIn("corroborated manual selection", self.full._status.description)

  def test_mici_fresh_install_keeps_every_control_visible(self):
    vehicle_items = (self.mici._stock_acc, self.mici._auto_follow, self.mici._slow_in_curves,
                     self.mici._acc_eco, self.mici._independent_steering)
    toggles = (self.mici._stock_acc, self.mici._auto_follow, self.mici._slow_in_curves, self.mici._independent_steering)
    self.assertEqual([item.param for item in toggles], [STOCK_ACC_TEST_PARAM, AUTO_FOLLOW_PARAM, CURVE_PARAM, LATERAL_TEST_PARAM])
    items = self.mici._scroller.items
    self.assertIs(items[0], self.mici._stock_acc)
    self.assertEqual(self.mici._status.get_value(), "not detected yet")
    self.assertEqual(self.mici._feature_status.get_value(), "not available yet")
    self.assertEqual(self.mici._vehicle_selection.get_value(), "auto detect")
    for item in items:
      self.assertTrue(item.is_visible)
    for item in vehicle_items:
      self.assertFalse(item.enabled)
    self.assertTrue(self.mici._vehicle_selection.enabled)
    self.assertTrue(self.mici._blindspot.enabled)

  def test_mici_policy_preferences_and_activation_have_split_gates(self):
    self.ui_state.CP = make_policy_cp(activation_evidence=False)
    self.mici._update_status()
    self.assertEqual(self.mici._status.get_value(), "Pacifica Hybrid (can)")
    self.assertEqual(self.mici._feature_status.get_value(), "unavailable")
    for item in (self.mici._stock_acc, self.mici._independent_steering):
      self.assertFalse(item.enabled)
    for item in (self.mici._auto_follow, self.mici._slow_in_curves, self.mici._acc_eco):
      self.assertTrue(item.enabled)

    self.ui_state.CP = make_policy_cp()
    self.mici._update_status()
    self.assertEqual(self.mici._feature_status.get_value(), "available")
    for item in (self.mici._stock_acc, self.mici._auto_follow, self.mici._slow_in_curves,
                 self.mici._acc_eco, self.mici._independent_steering):
      self.assertTrue(item.enabled)
    self.ui_state.started = True
    for item in (self.mici._stock_acc, self.mici._auto_follow, self.mici._slow_in_curves,
                 self.mici._acc_eco, self.mici._independent_steering, self.mici._vehicle_selection):
      self.assertFalse(item.enabled)

  def test_mici_selection_persists_canonical_value_only_offroad(self):
    selection = cast(FakeMultiToggle, self.mici._vehicle_selection)
    selection.select("pacifica hybrid")
    self.assertEqual(self.mici._params.get(SELECTION_KEY), CAR.CHRYSLER_PACIFICA_2019_HYBRID.value)
    selection.select("auto detect")
    self.assertEqual(self.mici._params.get(SELECTION_KEY), "")

    self.ui_state.started = True
    selection.select("pacifica hybrid")
    self.assertEqual(self.mici._params.get(SELECTION_KEY), "")
    self.assertEqual(selection.get_value(), "auto detect")
    self.assertIn("next vehicle startup", selection.description)
    self.assertIn("native vehicle evidence", selection.description)

  def test_both_settings_menus_register_dedicated_panels(self):
    root = Path(__file__).parents[3]
    full_settings = (root / "selfdrive/ui/layouts/settings/settings.py").read_text()
    mici_settings = (root / "selfdrive/ui/mici/layouts/settings/settings.py").read_text()
    full_toggles = (root / "selfdrive/ui/layouts/settings/toggles.py").read_text()
    mici_driving = (root / "selfdrive/ui/mici/layouts/settings/driving.py").read_text()
    self.assertIn('PanelInfo(tr_noop("PachyPilot"), PachyPilotLayout())', full_settings)
    self.assertIn('SettingsBigButton("pachypilot"', mici_settings)
    self.assertNotIn("pachypilot.ui.jve_settings", full_toggles)
    self.assertNotIn("pachypilot.ui.jve_settings", mici_driving)


if __name__ == "__main__":
  unittest.main()
