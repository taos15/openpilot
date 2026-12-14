"""Read-only PachyPilot HUD state, shared by the full-size and mici onroad HUDs.

Display only. Nothing here sends messages, writes params, or changes engagement,
controls, or settings. It reads carState and CarParams and turns them into a
small display state.

jvePilot reference (github.com/j-vanetten/openpilot, yellow branch, e72ca1ac):
  * "ready vs active": factory ACC is ready when ACC main is on
    (DAS_3.ACC_AVAILABLE, carState.cruiseState.available) and active when ACC
    is engaged (DAS_3.ACC_ACTIVE, carState.cruiseState.enabled).
  * pedal indication: the current speed is tinted green for gas and red for
    brake, with brake taking priority.

Differences from jvePilot, kept on purpose:
  * jvePilot scaled the tint by jvePilotCarState.pedalPressedAmount, a custom
    carState field built from ESP_8.BRK_PRESSURE and ECM_2.ACCEL. Upstream
    carState only has the gasPressed and brakePressed booleans, so the tint is
    on/off at a fixed strength. A proportional tint needs a schema change and
    stays pending.
  * Fails closed. If the platform is not the known Pacifica Hybrid platform, or
    carState is missing, stale, or invalid, nothing is shown. An ACC fault, a
    non-adaptive cruise mode, or an inconsistent ACC signal hides the ACC
    indicator instead of guessing.
"""
from dataclasses import dataclass
from enum import Enum

# Hard platform gate by fingerprint. CHRYSLER_PACIFICA_2019_HYBRID is the whole
# "Chrysler Pacifica Hybrid 2019-25" family in the pinned opendbc. The fingerprint
# can't tell model years apart, so this gate is the 2019-25 family, not only the
# 2025 target vehicle. Other platforms stay hidden until they are validated.
SUPPORTED_BRAND = "chrysler"
SUPPORTED_FINGERPRINTS = frozenset({"CHRYSLER_PACIFICA_2019_HYBRID"})

# Fixed tint strength, used because upstream carState has no pedal amount.
PEDAL_TINT_STRENGTH = 0.8

Rgba = tuple[int, int, int, int]

# jvePilot speed tint colors (QColor(0, 200, 0) gas, QColor(200, 0, 0) brake)
GAS_RGB = (0, 200, 0)
BRAKE_RGB = (200, 0, 0)


class AccState(Enum):
  UNKNOWN = "unknown"  # hidden: no trustworthy data
  OFF = "off"          # ACC main off
  READY = "ready"      # ACC main on, not engaged
  ACTIVE = "active"    # ACC engaged


class PedalState(Enum):
  UNKNOWN = "unknown"  # hidden: no trustworthy data
  NONE = "none"
  GAS = "gas"
  BRAKE = "brake"


@dataclass(frozen=True)
class JveHudState:
  acc: AccState = AccState.UNKNOWN
  pedal: PedalState = PedalState.UNKNOWN
  steer_assist: bool = False

  @property
  def show_acc(self) -> bool:
    return self.acc != AccState.UNKNOWN

  @property
  def show_pedal(self) -> bool:
    return self.pedal in (PedalState.GAS, PedalState.BRAKE)

  @property
  def show_steer_assist(self) -> bool:
    # This means a current lateral control request, not physical actuator motion.
    return self.steer_assist is True


HIDDEN = JveHudState()


def strict_bool(value) -> bool | None:
  """Return value if it is a real bool, else None (treated as unavailable)."""
  return value if isinstance(value, bool) else None


def is_supported_platform(CP) -> bool:
  """True only for the known Pacifica Hybrid platform on factory ACC."""
  if CP is None:
    return False
  try:
    return (CP.brand == SUPPORTED_BRAND and
            CP.carFingerprint in SUPPORTED_FINGERPRINTS and
            CP.pcmCruise is True and
            CP.openpilotLongitudinalControl is False and
            CP.notCar is False)
  except AttributeError:
    return False


def acc_state_from(cruise_available: bool, cruise_enabled: bool, acc_faulted: bool, non_adaptive: bool) -> AccState:
  if acc_faulted or non_adaptive:
    return AccState.UNKNOWN
  if cruise_enabled:
    # ACC can't be engaged with ACC main off; don't guess on inconsistent data
    return AccState.ACTIVE if cruise_available else AccState.UNKNOWN
  return AccState.READY if cruise_available else AccState.OFF


def pedal_state_from(gas_pressed: bool, brake_pressed: bool) -> PedalState:
  # brake first, matching jvePilot
  if brake_pressed:
    return PedalState.BRAKE
  if gas_pressed:
    return PedalState.GAS
  return PedalState.NONE


def compute_hud_state(CP, car_state, *, started: bool, received: bool, alive: bool, valid: bool,
                      live_CP=None, selfdrive_state=None, car_control=None,
                      lateral_received: bool = False, lateral_alive: bool = False, lateral_valid: bool = False) -> JveHudState:
  """Build the display state. Any missing, stale, or unexpected input returns HIDDEN.

  CP is the persisted CarParams the UI already uses. live_CP is the carParams
  message from this drive, if one was seen. When both exist they must agree.
  The three lateral flags each cover both selfdriveState and carControl. Steering
  assist is never carried over when either service is missing, stale, or invalid.
  """
  if not (started is True and received is True and alive is True and valid is True):
    return HIDDEN
  if car_state is None or not is_supported_platform(CP):
    return HIDDEN
  if live_CP is not None and (not is_supported_platform(live_CP) or live_CP.carFingerprint != CP.carFingerprint):
    return HIDDEN

  try:
    can_valid = strict_bool(car_state.canValid)
    can_timeout = strict_bool(car_state.canTimeout)
    gas_pressed = strict_bool(car_state.gasPressed)
    brake_pressed = strict_bool(car_state.brakePressed)
    acc_faulted = strict_bool(car_state.accFaulted)
    cruise = car_state.cruiseState
    cruise_available = strict_bool(cruise.available)
    cruise_enabled = strict_bool(cruise.enabled)
    non_adaptive = strict_bool(cruise.nonAdaptive)
  except AttributeError:
    return HIDDEN

  if can_valid is not True or can_timeout is not False:
    return HIDDEN

  acc = AccState.UNKNOWN
  if cruise_available is not None and cruise_enabled is not None and acc_faulted is not None and non_adaptive is not None:
    acc = acc_state_from(cruise_available, cruise_enabled, acc_faulted, non_adaptive)

  pedal = PedalState.UNKNOWN
  if gas_pressed is not None and brake_pressed is not None:
    pedal = pedal_state_from(gas_pressed, brake_pressed)

  steer_assist = False
  lateral_live = lateral_received is True and lateral_alive is True and lateral_valid is True
  if lateral_live and selfdrive_state is not None and car_control is not None and acc == AccState.READY:
    lateral_authorized = selfdrive_enabled = control_enabled = lat_active = long_active = None
    alert_clear = False
    try:
      lateral_authorized = strict_bool(selfdrive_state.pachypilotLateralAuthorized)
      selfdrive_enabled = strict_bool(selfdrive_state.enabled)
      control_enabled = strict_bool(car_control.enabled)
      lat_active = strict_bool(car_control.latActive)
      long_active = strict_bool(car_control.longActive)
      alert_clear = selfdrive_state.alertSize == 0
    except AttributeError:
      lateral_authorized = None

    # Permission alone is not activity. Require the current lateral request and
    # explicitly rule out normal openpilot engagement, longitudinal control, and alerts.
    steer_assist = (lateral_authorized is True and selfdrive_enabled is False and
                    control_enabled is False and lat_active is True and long_active is False and alert_clear)

  return JveHudState(acc=acc, pedal=pedal, steer_assist=steer_assist)


def tint_rgba(base: Rgba, pedal: PedalState, strength: float = PEDAL_TINT_STRENGTH) -> Rgba:
  """Blend a pedal color over base, like jvePilot drawing tinted text over the white speed."""
  if pedal == PedalState.BRAKE:
    rgb = BRAKE_RGB
  elif pedal == PedalState.GAS:
    rgb = GAS_RGB
  else:
    return base
  s = min(max(strength, 0.0), 1.0)
  r, g, b, a = base
  return (round(r + (rgb[0] - r) * s), round(g + (rgb[1] - g) * s), round(b + (rgb[2] - b) * s), a)
