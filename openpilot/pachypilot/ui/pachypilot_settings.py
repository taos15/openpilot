"""Dedicated PachyPilot settings panel for the full-size UI."""

from openpilot.common.params import Params
from openpilot.pachypilot.cruise.settings import AUTO_FOLLOW_PARAM, CURVE_PARAM, ECO_PARAM, STOCK_ACC_TEST_PARAM
from openpilot.pachypilot.lateral_authority import LATERAL_TEST_PARAM
from openpilot.pachypilot.ui.jve_settings import (
  ACC_ECO_DESCRIPTION, ACC_ECO_OPTIONS, ACC_ECO_TITLE,
  AUTO_FOLLOW_DESCRIPTION, AUTO_FOLLOW_TITLE,
  BLINDSPOT_HIGHLIGHT_DESCRIPTION, BLINDSPOT_HIGHLIGHT_PARAM, BLINDSPOT_HIGHLIGHT_TITLE,
  LATERAL_TEST_DESCRIPTION, LATERAL_TEST_TITLE,
  SLOW_IN_CURVES_DESCRIPTION, SLOW_IN_CURVES_TITLE,
  STOCK_ACC_TEST_DESCRIPTION, STOCK_ACC_TEST_TITLE,
  VEHICLE_SELECTION_DESCRIPTION, VEHICLE_SELECTION_OPTIONS, VEHICLE_SELECTION_TITLE,
  experimental_settings_enabled, feature_status, read_acc_eco, selected_vehicle_index, selected_vehicle_value,
  setting_description, vehicle_settings_enabled, vehicle_status,
)
from openpilot.pachypilot.vehicle_selection import SELECTED_VEHICLE_PARAM
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import ListItem, multiple_button_item, toggle_item
from openpilot.system.ui.widgets.scroller_tici import Scroller


class PachyPilotLayout(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()

    self._status = ListItem(
      title=lambda: tr(vehicle_status(ui_state.CP)[0]),
      description=lambda: tr(vehicle_status(ui_state.CP)[1]),
      action_item=None,
    )
    self._feature_status = ListItem(
      title=lambda: tr(feature_status(ui_state.CP)[0]),
      description=lambda: tr(feature_status(ui_state.CP)[1]),
      action_item=None,
    )
    self._vehicle_selection = multiple_button_item(
      lambda: tr(VEHICLE_SELECTION_TITLE),
      lambda: tr(VEHICLE_SELECTION_DESCRIPTION),
      buttons=[lambda option=option: tr(option) for option in VEHICLE_SELECTION_OPTIONS],
      button_width=320,
      callback=self._set_selected_vehicle,
      selected_index=selected_vehicle_index(self._params),
      icon="speed_limit.png",
    )
    self._vehicle_selection.action_item.set_enabled(ui_state.is_offroad)
    self._vehicle_toggles = {
      param: toggle_item(
        lambda title=title: tr(title),
        lambda description=description, activation=activation: tr(setting_description(description, ui_state.CP, activation)),
        self._params.get_bool(param),
        callback=lambda state, p=param: self._set_vehicle_toggle(state, p),
        icon=icon,
        enabled=self._activation_controls_enabled if activation else self._controls_enabled,
      )
      for param, title, description, icon, activation in (
        (STOCK_ACC_TEST_PARAM, STOCK_ACC_TEST_TITLE, STOCK_ACC_TEST_DESCRIPTION, "speed_limit.png", True),
        (AUTO_FOLLOW_PARAM, AUTO_FOLLOW_TITLE, AUTO_FOLLOW_DESCRIPTION, "speed_limit.png", False),
        (CURVE_PARAM, SLOW_IN_CURVES_TITLE, SLOW_IN_CURVES_DESCRIPTION, "speed_limit.png", False),
        (LATERAL_TEST_PARAM, LATERAL_TEST_TITLE, LATERAL_TEST_DESCRIPTION, "chffr_wheel.png", True),
      )
    }
    self._acc_eco = multiple_button_item(
      lambda: tr(ACC_ECO_TITLE),
      lambda: tr(setting_description(ACC_ECO_DESCRIPTION, ui_state.CP)),
      buttons=[lambda option=option: tr(option) for option in ACC_ECO_OPTIONS],
      button_width=190,
      callback=self._set_acc_eco,
      selected_index=read_acc_eco(self._params),
      icon="speed_limit.png",
    )
    self._acc_eco.action_item.set_enabled(self._controls_enabled)
    self._blindspot = toggle_item(
      lambda: tr(BLINDSPOT_HIGHLIGHT_TITLE),
      lambda: tr(BLINDSPOT_HIGHLIGHT_DESCRIPTION),
      self._params.get_bool(BLINDSPOT_HIGHLIGHT_PARAM),
      callback=self._set_blindspot,
      icon="warning.png",
    )

    self._scroller = Scroller([
      self._status,
      self._feature_status,
      self._vehicle_selection,
      self._vehicle_toggles[STOCK_ACC_TEST_PARAM],
      self._vehicle_toggles[AUTO_FOLLOW_PARAM],
      self._vehicle_toggles[CURVE_PARAM],
      self._acc_eco,
      self._vehicle_toggles[LATERAL_TEST_PARAM],
      self._blindspot,
    ], line_separator=True, spacing=0)
    ui_state.add_offroad_transition_callback(self._refresh_values)

  @staticmethod
  def _controls_enabled() -> bool:
    return vehicle_settings_enabled(ui_state.CP, ui_state.is_offroad())

  @staticmethod
  def _activation_controls_enabled() -> bool:
    return experimental_settings_enabled(ui_state.CP, ui_state.is_offroad())

  def _set_vehicle_toggle(self, state: bool, param: str) -> None:
    enabled = self._activation_controls_enabled() if param in (STOCK_ACC_TEST_PARAM, LATERAL_TEST_PARAM) else self._controls_enabled()
    if enabled:
      self._params.put_bool(param, state, block=True)
    else:
      self._refresh_values()

  def _set_acc_eco(self, button_index: int) -> None:
    if self._controls_enabled() and button_index in (0, 1, 2):
      self._params.put(ECO_PARAM, button_index, block=True)
    else:
      self._acc_eco.action_item.set_selected_button(read_acc_eco(self._params))

  def _set_selected_vehicle(self, button_index: int) -> None:
    value = selected_vehicle_value(button_index)
    if ui_state.is_offroad() and value is not None:
      self._params.put(SELECTED_VEHICLE_PARAM, value, block=True)
    else:
      self._vehicle_selection.action_item.set_selected_button(selected_vehicle_index(self._params))

  def _set_blindspot(self, state: bool) -> None:
    self._params.put_bool(BLINDSPOT_HIGHLIGHT_PARAM, state, block=True)

  def _refresh_values(self) -> None:
    for param, item in self._vehicle_toggles.items():
      item.action_item.set_state(self._params.get_bool(param))
    self._blindspot.action_item.set_state(self._params.get_bool(BLINDSPOT_HIGHLIGHT_PARAM))
    self._acc_eco.action_item.set_selected_button(read_acc_eco(self._params))
    self._vehicle_selection.action_item.set_selected_button(selected_vehicle_index(self._params))

  def show_event(self) -> None:
    super().show_event()
    self._scroller.show_event()
    self._refresh_values()

  def _render(self, rect) -> None:
    self._scroller.render(rect)
