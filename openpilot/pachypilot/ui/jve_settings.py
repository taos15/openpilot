"""Shared PachyPilot/JVE setting metadata and display-preference reads for both UIs."""
import time
from typing import Protocol

from opendbc.car.chrysler.values import CAR
from openpilot.common.params import Params
from openpilot.pachypilot.cruise.live import has_pacifica_activation_evidence, supports_pacifica_features
from openpilot.pachypilot.cruise.settings import AUTO_FOLLOW_PARAM, CURVE_PARAM, ECO_PARAM
from openpilot.pachypilot.vehicle_selection import SELECTED_VEHICLE_PARAM
from openpilot.selfdrive.ui.ui_state import ui_state

# Same key as jvePilot yellow e72ca1ac, so existing user preferences carry over.
BLINDSPOT_HIGHLIGHT_PARAM = "jvePilot.settings.blindspotHighlight"
BLINDSPOT_HIGHLIGHT_TITLE = "Blind Spot Lane Highlight"
BLINDSPOT_HIGHLIGHT_TITLE_MICI = "blind spot lane highlight"
BLINDSPOT_HIGHLIGHT_DESCRIPTION = "When a vehicle is detected in your blind spot, the adjacent lane line turns bold red."
BLINDSPOT_HIGHLIGHT_DESCRIPTION_MICI = ("When a vehicle is detected in your blind spot, the adjacent lane line turns bold red.\n" +
                                        "Display only, on by default. No red line does not mean the lane is clear.")

# Experimental activation and policy controls remain visible before vehicle
# detection so a fresh install never looks like an unmodified upstream UI.
STOCK_ACC_TEST_TITLE = "Experimental: Stock ACC speed & follow"
STOCK_ACC_TEST_TITLE_MICI = "experimental: stock ACC\nspeed & follow"
STOCK_ACC_TEST_DESCRIPTION = (
  "Experimental and not yet validated. Automatically adjusts factory ACC speed and following distance; " +
  "factory ACC keeps throttle and brake control."
)
LATERAL_TEST_TITLE = "Experimental: Independent steering"
LATERAL_TEST_TITLE_MICI = "experimental: independent\nsteering"
LATERAL_TEST_DESCRIPTION = (
  "Experimental and not yet validated. Steering independently of factory ACC requires a deliberate physical " +
  "switch action; braking, cancellation, or a fault removes authorization."
)

VEHICLE_NOT_DETECTED_TITLE = "Vehicle: not detected yet"
VEHICLE_NOT_RECOGNIZED_TITLE = "Vehicle: not recognized"
VEHICLE_NOT_DETECTED_DESCRIPTION = (
  "Start the car once so PachyPilot can identify the native vehicle platform. " +
  "Identification and experimental feature availability are shown separately."
)
VEHICLE_NOT_RECOGNIZED_DESCRIPTION = (
  "The native identification result is MOCK, so no vehicle platform was recognized. " +
  "A selection request does not replace this result unless native checks corroborate it."
)

FEATURE_NOT_DETECTED_TITLE = "Experimental activation: not available yet"
FEATURE_AVAILABLE_TITLE = "Experimental activation: available"
FEATURE_UNAVAILABLE_TITLE = "Experimental activation: unavailable"
FEATURE_NOT_DETECTED_DESCRIPTION = "Start the car once to check platform compatibility and native activation evidence."
FEATURE_AVAILABLE_DESCRIPTION = (
  "Activation toggles and policy preferences can be changed while parked. " +
  "Policy preferences do not enable experimental behavior by themselves."
)
FEATURE_EVIDENCE_REQUIRED_DESCRIPTION = (
  "The platform is compatible, so policy preferences can be changed while parked. " +
  "Native activation evidence is still required before either experimental activation toggle can be enabled."
)
FEATURE_UNAVAILABLE_DESCRIPTION = (
  "The identified platform or its current vehicle capabilities are not compatible with PachyPilot experimental features. " +
  "All experimental controls remain visible but cannot be changed."
)

SUPPORTED_MANUAL_VEHICLE = CAR.CHRYSLER_PACIFICA_2019_HYBRID.value
VEHICLE_SELECTION_TITLE = "Vehicle selection"
VEHICLE_SELECTION_TITLE_MICI = "vehicle selection"
VEHICLE_SELECTION_OPTIONS = ("Auto detect", "Pacifica Hybrid")
VEHICLE_SELECTION_OPTIONS_MICI = ("auto detect", "pacifica hybrid")
VEHICLE_SELECTION_DESCRIPTION = (
  "Auto detect is recommended. Selection changes take effect on the next vehicle startup. " +
  "Experimental activation still requires native vehicle evidence. Park to change."
)
VEHICLE_SELECTION_DESCRIPTION_MICI = (
  "Auto detect is recommended.\nSelection changes take effect on the next vehicle startup.\n" +
  "Experimental activation still requires native vehicle evidence.\nPark to change."
)

ACTIVATION_SETTING_INSTRUCTIONS = (
  "Requires a compatible vehicle and native activation evidence. Park to change; applies on your next drive."
)
POLICY_SETTING_INSTRUCTIONS = (
  "Requires a compatible vehicle. This preference does not enable experimental behavior by itself. " +
  "Park to change; applies on your next drive."
)

# These preferences customize the behavior enabled by STOCK_ACC_TEST_PARAM.
STOCK_ACC_POLICY_PARAMS = frozenset({AUTO_FOLLOW_PARAM, CURVE_PARAM, ECO_PARAM})
AUTO_FOLLOW_TITLE = "Auto Follow"
AUTO_FOLLOW_TITLE_MICI = "auto follow"
AUTO_FOLLOW_DESCRIPTION = "Automatically adjust the following distance with speed when using factory ACC."
AUTO_FOLLOW_DESCRIPTION_MICI = "Automatically adjust following distance with speed when using factory ACC."
SLOW_IN_CURVES_TITLE = "Slow in Curves"
SLOW_IN_CURVES_TITLE_MICI = "slow in curves"
SLOW_IN_CURVES_DESCRIPTION = "Reduce the factory ACC target speed for curves."
SLOW_IN_CURVES_DESCRIPTION_MICI = "Reduce the factory ACC target speed for curves."
ACC_ECO_TITLE = "ACC Eco"
ACC_ECO_TITLE_MICI = "ACC eco"
ACC_ECO_OPTIONS = ("Off", "Eco 1", "Eco 2")
ACC_ECO_OPTIONS_MICI = ("off", "eco 1", "eco 2")
ACC_ECO_DESCRIPTION = "Choose how gently factory ACC accelerates. Eco 2 is gentler than Eco 1."
ACC_ECO_DESCRIPTION_MICI = "Choose how gently factory ACC accelerates.\nEco 2 is gentler than Eco 1."


class DisplayParams(Protocol):
  def get(self, key: str) -> bool | str | None: ...
  def get_default_value(self, key: str) -> bool | str | None: ...


def read_blindspot_highlight(params: DisplayParams) -> bool:
  """Read the display preference, honoring its declared default before manager has written it.
  Params converts BOOL values to Python bools; string forms are accepted for simple test fakes."""
  value = params.get(BLINDSPOT_HIGHLIGHT_PARAM)
  if value is None:
    default = params.get_default_value(BLINDSPOT_HIGHLIGHT_PARAM)
    return True if default is None else bool(default) if isinstance(default, bool) else default == "1"
  return value if isinstance(value, bool) else value == "1"


def stock_acc_policy_available(CP) -> bool:
  """Check platform and capability compatibility without requiring activation evidence."""
  if CP is None:
    return False
  try:
    return supports_pacifica_features(CP)
  except (AttributeError, IndexError):
    return False


def experimental_activation_available(CP) -> bool:
  """Activation requires both a compatible platform and native activation evidence."""
  if not stock_acc_policy_available(CP):
    return False
  try:
    return has_pacifica_activation_evidence(CP)
  except (AttributeError, IndexError):
    return False


def vehicle_status(CP) -> tuple[str, str]:
  """Report native identification independently of feature availability."""
  if CP is None:
    return VEHICLE_NOT_DETECTED_TITLE, VEHICLE_NOT_DETECTED_DESCRIPTION
  platform = str(CP.carFingerprint)
  if platform == "MOCK":
    return VEHICLE_NOT_RECOGNIZED_TITLE, VEHICLE_NOT_RECOGNIZED_DESCRIPTION
  source = str(CP.fingerprintSource)
  platform_name = "Pacifica Hybrid" if platform == SUPPORTED_MANUAL_VEHICLE else platform
  if source == "fixed":
    description = "Identification source: fixed. A fixed/manual platform source was used for this startup."
  else:
    description = f"Identification source: {source}. This is the native automatic result."
  return f"Vehicle: {platform_name} ({source})", description


def feature_status(CP) -> tuple[str, str]:
  """Report activation availability without conflating it with identification."""
  if CP is None:
    return FEATURE_NOT_DETECTED_TITLE, FEATURE_NOT_DETECTED_DESCRIPTION
  if experimental_activation_available(CP):
    return FEATURE_AVAILABLE_TITLE, FEATURE_AVAILABLE_DESCRIPTION
  if stock_acc_policy_available(CP):
    return FEATURE_UNAVAILABLE_TITLE, FEATURE_EVIDENCE_REQUIRED_DESCRIPTION
  return FEATURE_UNAVAILABLE_TITLE, FEATURE_UNAVAILABLE_DESCRIPTION


def vehicle_settings_enabled(CP, offroad: bool) -> bool:
  """Policy preferences need only a compatible platform and a parked vehicle."""
  return offroad and stock_acc_policy_available(CP)


def experimental_settings_enabled(CP, offroad: bool) -> bool:
  """Activation toggles additionally require native activation evidence."""
  return offroad and experimental_activation_available(CP)


def setting_description(description: str, CP, activation: bool = False) -> str:
  """Keep the reason a disabled control cannot be used in its own description."""
  if CP is None:
    requirement = "Start the car once so PachyPilot can identify the vehicle."
  elif not stock_acc_policy_available(CP):
    requirement = "This experimental setting is unavailable on the identified vehicle."
  elif activation and not experimental_activation_available(CP):
    requirement = "Experimental activation requires native activation evidence."
  else:
    requirement = ""
  return " ".join(part for part in (description, requirement, "Park to change; applies on your next drive.") if part)


def selected_vehicle_index(params: DisplayParams) -> int:
  """Unset, empty, and unknown values all retain the native Auto detect default."""
  return 1 if params.get(SELECTED_VEHICLE_PARAM) == SUPPORTED_MANUAL_VEHICLE else 0


def selected_vehicle_value(index: int) -> str | None:
  """Map the two UI choices to the persistent string representation."""
  if index == 0:
    return ""
  if index == 1:
    return SUPPORTED_MANUAL_VEHICLE
  return None


def read_acc_eco(params: DisplayParams) -> int:
  """Read the three-way preference, falling back to the registered Eco 1 default."""
  value = params.get(ECO_PARAM)
  if value is None:
    value = params.get_default_value(ECO_PARAM)
  if isinstance(value, bool):
    return 1
  try:
    level = int(value) if value is not None else 1
  except (TypeError, ValueError):
    return 1
  return level if level in (0, 1, 2) else 1


class DisplayPreferences:
  """Cached param reads for onroad drawing, so no param I/O happens every frame."""
  def __init__(self, refresh_period: float = 1.0):
    self._params: Params | None = None
    self._params_failed_at: float | None = None
    self._last_refresh = float("-inf")
    self._refresh_period = refresh_period
    self.blindspot_highlight = True  # on by default

  def refresh(self, force: bool = False) -> None:
    now = time.monotonic()
    if not force and now - self._last_refresh < self._refresh_period:
      return
    self._last_refresh = now
    # param reads come from the UI's shared handle when it has one
    if self._params is None:
      if ui_state.params is not None:
        self._params = ui_state.params
      elif self._params_failed_at is None or now - self._params_failed_at >= 5.0:
        try:
          self._params = Params()
        except Exception:
          self._params_failed_at = now
          return
      else:
        return
    try:
      self.blindspot_highlight = read_blindspot_highlight(self._params)
    except Exception:
      # display must not take down the UI; keep the previous preference and retry next refresh
      self._params_failed_at = now
