"""Dedicated PachyPilot settings panel for the compact mici UI."""

from openpilot.common.params import Params
from openpilot.pachypilot.cruise.settings import AUTO_FOLLOW_PARAM, CURVE_PARAM, ECO_PARAM, STOCK_ACC_TEST_PARAM
from openpilot.pachypilot.lateral_authority import LATERAL_TEST_PARAM
from openpilot.pachypilot.ui.jve_settings import (
  ACC_ECO_DESCRIPTION_MICI, ACC_ECO_OPTIONS_MICI, ACC_ECO_TITLE_MICI,
  ACTIVATION_SETTING_INSTRUCTIONS, AUTO_FOLLOW_DESCRIPTION_MICI, AUTO_FOLLOW_TITLE_MICI,
  BLINDSPOT_HIGHLIGHT_DESCRIPTION_MICI, BLINDSPOT_HIGHLIGHT_PARAM, BLINDSPOT_HIGHLIGHT_TITLE_MICI,
  LATERAL_TEST_DESCRIPTION, LATERAL_TEST_TITLE_MICI, POLICY_SETTING_INSTRUCTIONS,
  SLOW_IN_CURVES_DESCRIPTION_MICI, SLOW_IN_CURVES_TITLE_MICI,
  STOCK_ACC_TEST_DESCRIPTION, STOCK_ACC_TEST_TITLE_MICI,
  VEHICLE_SELECTION_DESCRIPTION_MICI, VEHICLE_SELECTION_OPTIONS_MICI, VEHICLE_SELECTION_TITLE_MICI,
  experimental_settings_enabled, feature_status, selected_vehicle_index, selected_vehicle_value,
  vehicle_settings_enabled, vehicle_status,
)
from openpilot.pachypilot.vehicle_selection import SELECTED_VEHICLE_PARAM
from openpilot.selfdrive.ui.mici.widgets.button import BigMultiToggle, BigMultiParamToggle, BigParamControl, GreyBigButton
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets.scroller import NavScroller


def _vehicle_setting_description(description: str, activation: bool = False) -> str:
  instructions = ACTIVATION_SETTING_INSTRUCTIONS if activation else POLICY_SETTING_INSTRUCTIONS
  return f"{description}\n{instructions}"


class PachyPilotLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()

    self._status = GreyBigButton(
      "vehicle status", "not detected yet",
      description="Native vehicle identification is shown separately from experimental feature availability. " +
                  "Fixed identifies a fixed/manual platform source; other sources are automatic results.",
    )
    self._feature_status = GreyBigButton(
      "experimental activation", "not available yet",
      description="Activation toggles require a compatible platform and native activation evidence. " +
                  "Policy preferences need only a compatible platform and do not enable experimental behavior by themselves.",
    )
    self._vehicle_selection = BigMultiToggle(
      VEHICLE_SELECTION_TITLE_MICI, list(VEHICLE_SELECTION_OPTIONS_MICI),
      select_callback=self._set_selected_vehicle,
      description=VEHICLE_SELECTION_DESCRIPTION_MICI,
    )
    self._vehicle_selection.set_enabled(ui_state.is_offroad)
    self._refresh_vehicle_selection()
    self._stock_acc = BigParamControl(
      STOCK_ACC_TEST_TITLE_MICI, STOCK_ACC_TEST_PARAM,
      description=_vehicle_setting_description(STOCK_ACC_TEST_DESCRIPTION, activation=True),
    )
    self._auto_follow = BigParamControl(
      AUTO_FOLLOW_TITLE_MICI, AUTO_FOLLOW_PARAM,
      description=_vehicle_setting_description(AUTO_FOLLOW_DESCRIPTION_MICI),
    )
    self._slow_in_curves = BigParamControl(
      SLOW_IN_CURVES_TITLE_MICI, CURVE_PARAM,
      description=_vehicle_setting_description(SLOW_IN_CURVES_DESCRIPTION_MICI),
    )
    self._acc_eco = BigMultiParamToggle(
      ACC_ECO_TITLE_MICI, ECO_PARAM, list(ACC_ECO_OPTIONS_MICI),
      description=_vehicle_setting_description(ACC_ECO_DESCRIPTION_MICI),
    )
    self._independent_steering = BigParamControl(
      LATERAL_TEST_TITLE_MICI, LATERAL_TEST_PARAM,
      description=_vehicle_setting_description(LATERAL_TEST_DESCRIPTION, activation=True),
    )
    self._blindspot = BigParamControl(
      BLINDSPOT_HIGHLIGHT_TITLE_MICI, BLINDSPOT_HIGHLIGHT_PARAM,
      description=BLINDSPOT_HIGHLIGHT_DESCRIPTION_MICI,
    )

    self._scroller.add_widgets([
      self._stock_acc,
      self._status,
      self._feature_status,
      self._vehicle_selection,
      self._auto_follow,
      self._slow_in_curves,
      self._acc_eco,
      self._independent_steering,
      self._blindspot,
    ])
    for item in (self._auto_follow, self._slow_in_curves, self._acc_eco):
      item.set_enabled(lambda: vehicle_settings_enabled(ui_state.CP, ui_state.is_offroad()))
    for item in (self._stock_acc, self._independent_steering):
      item.set_enabled(lambda: experimental_settings_enabled(ui_state.CP, ui_state.is_offroad()))

    self._refresh_toggles = (
      (STOCK_ACC_TEST_PARAM, self._stock_acc),
      (AUTO_FOLLOW_PARAM, self._auto_follow),
      (CURVE_PARAM, self._slow_in_curves),
      (LATERAL_TEST_PARAM, self._independent_steering),
      (BLINDSPOT_HIGHLIGHT_PARAM, self._blindspot),
    )
    ui_state.add_offroad_transition_callback(self._refresh_values)
    self._update_status()

  def _update_status(self) -> None:
    value = vehicle_status(ui_state.CP)[0].removeprefix("Vehicle: ")
    if self._status.get_value() != value:
      self._status.set_value(value)
    feature_value = feature_status(ui_state.CP)[0].removeprefix("Experimental activation: ")
    if self._feature_status.get_value() != feature_value:
      self._feature_status.set_value(feature_value)

  def _set_selected_vehicle(self, option: str) -> None:
    try:
      index = VEHICLE_SELECTION_OPTIONS_MICI.index(option)
    except ValueError:
      index = -1
    value = selected_vehicle_value(index)
    if ui_state.is_offroad() and value is not None:
      self._params.put(SELECTED_VEHICLE_PARAM, value, block=True)
    else:
      self._refresh_vehicle_selection()

  def _refresh_vehicle_selection(self) -> None:
    self._vehicle_selection.set_value(VEHICLE_SELECTION_OPTIONS_MICI[selected_vehicle_index(self._params)])

  def _update_state(self) -> None:
    super()._update_state()
    self._update_status()

  def _refresh_values(self) -> None:
    for _param, item in self._refresh_toggles:
      item.refresh()
    self._acc_eco._load_value()
    self._refresh_vehicle_selection()

  def show_event(self) -> None:
    super().show_event()
    self._update_status()
    self._refresh_values()
