import math
from dataclasses import dataclass

from opendbc.can.parser import MAX_BAD_COUNTER
from opendbc.car import structs
from opendbc.car.chrysler.values import CAR, ChryslerSafetyFlags
from opendbc.car.common.conversions import Conversions as CV

PACHYPILOT_ACC_READBACK_MAX_AGE_NS = 200_000_000
PACHYPILOT_ACC_ACK_TIMEOUT_NS = 300_000_000
PACHYPILOT_ACC_COMMAND_INTERVAL_NS = 100_000_000
PACHYPILOT_ACC_MAX_ATTEMPTS = 3
PACHYPILOT_ACC_ECHO_TIMEOUT_NS = 500_000_000
PACHYPILOT_ACC_CARS = frozenset({CAR.CHRYSLER_PACIFICA_2019_HYBRID})

_BUTTON_SIGNALS = (
  "ACC_Cancel",
  "ACC_Distance_Dec",
  "ACC_Accel",
  "ACC_Decel",
  "ACC_Resume",
  "Cruise_OnOff",
  "ACC_OnOff",
  "ACC_Distance_Inc",
)
_BUTTON_ALIASES = {
  "ACC_Cancel": "cancel",
  "ACC_Distance_Dec": "distance_dec",
  "ACC_Accel": "accel",
  "ACC_Decel": "decel",
  "ACC_Resume": "resume",
  "Cruise_OnOff": "cruise_on_off",
  "ACC_OnOff": "acc_on_off",
  "ACC_Distance_Inc": "distance_inc",
}


@dataclass(frozen=True, slots=True)
class PachypilotAccReadback:
  observed_at_ns: int
  follow_distance_bars: int
  observed_set_speed_mps: float
  manual_speed_pressed: bool
  manual_gap_pressed: bool
  manual_cancel_pressed: bool
  manual_engage_pressed: bool
  manual_main_pressed: bool = False
  physical_observed_at_ns: int = 0
  das_4_observed_at_ns: int = 0
  observed_set_speed_mph: float = 0.0


@dataclass(frozen=True, slots=True)
class _PhysicalButtons:
  observed_at_ns: int
  values: tuple[bool, ...]


@dataclass(frozen=True, slots=True)
class _TransmittedButtons:
  sent_at_ns: int
  counter: int
  values: tuple[bool, ...]


@dataclass(frozen=True, slots=True)
class _Targets:
  speed_mps: float | None
  gap_bars: int | None
  is_metric: bool


@dataclass(slots=True)
class _Action:
  button: str
  targets: _Targets
  sent_at_ns: int
  attempts: int = 1
  baseline: int = 0
  expected: int = 0
  speed_baseline: tuple[int, int] | None = None
  direction: int = 0


def pachypilot_acc_enabled(CP: structs.CarParams) -> bool:
  # card can replace the initial params after constructing CarState/CarController.
  return (CP.carFingerprint in PACHYPILOT_ACC_CARS and
          bool(CP.safetyConfigs and (CP.safetyConfigs[0].safetyParam & ChryslerSafetyFlags.PACHYPILOT_ACC)))


class PachypilotAccState:
  """Builds a coherent stock-ACC snapshot, excluding locally transmitted button echoes."""

  def __init__(self):
    self.readback: PachypilotAccReadback | None = None
    self._physical_buttons: _PhysicalButtons | None = None
    self._transmitted_buttons: list[_TransmittedButtons] = []
    self._cancel_event_at_ns = 0
    self._main_event_at_ns = 0

  def note_cruise_button_tx(self, sent_at_ns: int, counter: int, **buttons: bool) -> None:
    values = tuple(bool(buttons.get(_BUTTON_ALIASES[signal], buttons.get(signal, False))) for signal in _BUTTON_SIGNALS)
    self._transmitted_buttons.append(_TransmittedButtons(sent_at_ns, counter % 0x10, values))

  @staticmethod
  def _message_state(cp, name: str):
    msg = cp.dbc.name_to_msg.get(name)
    if msg is None:
      return None
    state = cp.message_states.get(msg.address)
    if state is None or not state.timestamps or state.counter_fail >= MAX_BAD_COUNTER:
      return None
    return state

  @classmethod
  def _sample_timestamp(cls, cp, name: str, signals: tuple[str, ...]) -> int | None:
    if cls._message_state(cp, name) is None:
      return None
    timestamps = cp.ts_nanos.get(name, {})
    sample_timestamps = [timestamps.get(signal, 0) for signal in signals]
    if any(ts <= 0 for ts in sample_timestamps) or len(set(sample_timestamps)) != 1:
      return None
    return sample_timestamps[0]

  def _update_physical_buttons(self, cp, now_nanos: int) -> None:
    self._transmitted_buttons = [tx for tx in self._transmitted_buttons
                                 if now_nanos - tx.sent_at_ns <= PACHYPILOT_ACC_ECHO_TIMEOUT_NS]

    all_values = cp.vl_all.get("CRUISE_BUTTONS", {})
    counters = all_values.get("COUNTER", [])
    if not counters:
      return
    if any(len(all_values.get(signal, [])) != len(counters) for signal in _BUTTON_SIGNALS):
      self._physical_buttons = None
      return

    state = self._message_state(cp, "CRUISE_BUTTONS")
    if state is None or len(state.timestamps) < len(counters):
      self._physical_buttons = None
      return
    timestamps = list(state.timestamps)[-len(counters):]

    for i, counter in enumerate(counters):
      values = tuple(all_values[signal][i] == 1 for signal in _BUTTON_SIGNALS)
      observed_at_ns = timestamps[i]
      if values[_BUTTON_SIGNALS.index("ACC_Cancel")]:
        self._cancel_event_at_ns = observed_at_ns
      if values[_BUTTON_SIGNALS.index("Cruise_OnOff")] or values[_BUTTON_SIGNALS.index("ACC_OnOff")]:
        self._main_event_at_ns = observed_at_ns
      echo = next((tx for tx in self._transmitted_buttons
                   if observed_at_ns >= tx.sent_at_ns and tx.counter == int(counter) % 0x10 and tx.values == values), None)
      if echo is not None:
        self._transmitted_buttons.remove(echo)
        if (values[_BUTTON_SIGNALS.index("ACC_Cancel")] or values[_BUTTON_SIGNALS.index("Cruise_OnOff")] or
            values[_BUTTON_SIGNALS.index("ACC_OnOff")]):
          # Potential driver stop/main-switch evidence is never discarded, even when provenance is ambiguous.
          self._physical_buttons = _PhysicalButtons(observed_at_ns, values)
        # Other identical physical presses are deliberately ignored too: their provenance is ambiguous.
        continue
      self._physical_buttons = _PhysicalButtons(observed_at_ns, values)

  def update(self, cp, cp_cruise) -> None:
    self.readback = None
    now_nanos = max(cp._last_update_nanos, cp_cruise._last_update_nanos)
    self._update_physical_buttons(cp, now_nanos)

    das_3_ts = self._sample_timestamp(cp_cruise, "DAS_3", ("ACC_AVAILABLE", "ACC_ACTIVE", "ACC_FAULTED"))
    das_4_ts = self._sample_timestamp(cp_cruise, "DAS_4", ("ACC_SET_SPEED_KPH", "ACC_SET_SPEED_MPH", "ACC_DISTANCE_CONFIG_2", "ACC_STATE"))
    if das_3_ts is None or das_4_ts is None or self._physical_buttons is None:
      return
    if self._message_state(cp, "CRUISE_BUTTONS") is None:
      return

    cancel_fresh = 0 < self._cancel_event_at_ns <= now_nanos and now_nanos - self._cancel_event_at_ns <= PACHYPILOT_ACC_READBACK_MAX_AGE_NS
    main_fresh = 0 < self._main_event_at_ns <= now_nanos and now_nanos - self._main_event_at_ns <= PACHYPILOT_ACC_READBACK_MAX_AGE_NS
    physical_evidence = [self._physical_buttons.observed_at_ns]
    if cancel_fresh:
      physical_evidence.append(self._cancel_event_at_ns)
    if main_fresh:
      physical_evidence.append(self._main_event_at_ns)
    observed_at_ns = min(das_3_ts, das_4_ts, *physical_evidence)
    if observed_at_ns <= 0 or now_nanos < observed_at_ns or now_nanos - observed_at_ns > PACHYPILOT_ACC_READBACK_MAX_AGE_NS:
      return

    speed_kph = cp_cruise.vl["DAS_4"]["ACC_SET_SPEED_KPH"]
    speed_mph = cp_cruise.vl["DAS_4"]["ACC_SET_SPEED_MPH"]
    gap_bars = cp_cruise.vl["DAS_4"]["ACC_DISTANCE_CONFIG_2"]
    if (not math.isfinite(speed_kph) or speed_kph < 0 or not math.isfinite(speed_mph) or speed_mph < 0 or
        abs(speed_mph - speed_kph * CV.KPH_TO_MPH) > 0.51 or
        not math.isfinite(gap_bars) or gap_bars != int(gap_bars) or not 0 <= gap_bars <= 3):
      return

    buttons = dict(zip(_BUTTON_SIGNALS, self._physical_buttons.values, strict=True))
    speed_pressed = buttons["ACC_Accel"] or buttons["ACC_Decel"]
    self.readback = PachypilotAccReadback(
      observed_at_ns=observed_at_ns,
      follow_distance_bars=int(gap_bars),
      observed_set_speed_mps=float(speed_kph * CV.KPH_TO_MS),
      manual_speed_pressed=speed_pressed,
      manual_gap_pressed=buttons["ACC_Distance_Inc"] or buttons["ACC_Distance_Dec"],
      # Incremental speed buttons can also engage stock ACC. Main switches are tracked separately, never as engagement.
      manual_engage_pressed=buttons["ACC_Resume"] or speed_pressed,
      # Stop/main presses are fresh events, so press->neutral in one parser batch cannot erase them.
      manual_cancel_pressed=buttons["ACC_Cancel"] or cancel_fresh,
      manual_main_pressed=buttons["Cruise_OnOff"] or buttons["ACC_OnOff"] or main_fresh,
      physical_observed_at_ns=self._physical_buttons.observed_at_ns,
      das_4_observed_at_ns=das_4_ts,
      observed_set_speed_mph=float(speed_mph),
    )


class PachypilotAccController:
  """Converts one-tick targets into acknowledged, one-at-a-time native ACC button requests."""

  def __init__(self, CP: structs.CarParams):
    self.CP = CP
    self._targets: _Targets | None = None
    self._action: _Action | None = None
    self._last_sent_ns: int | None = None
    self._latched = False
    self._stock_acc_engaged = False
    self._reengagement_pending = False

  def set_targets(self, *, speed_mps: float | None, gap_bars: int | None, is_metric: bool) -> None:
    valid_speed = speed_mps is None or (not isinstance(speed_mps, bool) and isinstance(speed_mps, int | float) and
                                        math.isfinite(speed_mps) and speed_mps >= 0)
    valid_gap = gap_bars is None or (not isinstance(gap_bars, bool) and isinstance(gap_bars, int) and 0 <= gap_bars <= 3)
    if not valid_speed or not valid_gap or not isinstance(is_metric, bool):
      # Malformed input revokes permission just like an explicit all-None request.
      self._targets = _Targets(None, None, True)
      return
    self._targets = _Targets(None if speed_mps is None else float(speed_mps), gap_bars, is_metric)

  @staticmethod
  def _observed_speeds(readback: PachypilotAccReadback) -> tuple[int, int]:
    return (int(math.floor(readback.observed_set_speed_mps * CV.MS_TO_KPH + 0.5)),
            int(math.floor(readback.observed_set_speed_mph + 0.5)))

  @staticmethod
  def _direction(value: float) -> int:
    return (value > 0) - (value < 0)

  @staticmethod
  def _speed_progress_allowed(speed_kph: int, speed_mph: int, direction: int, target_mps: float) -> bool:
    # Treat either displayed unit as the possible native step. Never cross the target under either hypothesis.
    speeds_mps = (speed_kph * CV.KPH_TO_MS, speed_mph * CV.MPH_TO_MS)
    if direction > 0:
      return max(speeds_mps) <= target_mps + 1e-9
    return min(speeds_mps) >= target_mps - 1e-9

  @classmethod
  def _speed_command(cls, readback: PachypilotAccReadback, target_mps: float) -> tuple[str, int] | None:
    # is_metric is only a UI preference: neither it nor coherent DAS_4 values identify the native button unit.
    speed_kph, speed_mph = cls._observed_speeds(readback)
    kph_direction = cls._direction(target_mps * CV.MS_TO_KPH - speed_kph)
    mph_direction = cls._direction(target_mps * CV.MS_TO_MPH - speed_mph)
    if kph_direction == 0 or kph_direction != mph_direction:
      return None
    if not cls._speed_progress_allowed(speed_kph + kph_direction, speed_mph + kph_direction, kph_direction, target_mps):
      return None
    return ("accel" if kph_direction > 0 else "decel"), kph_direction

  @classmethod
  def _valid_speed_ack(cls, action: _Action, readback: PachypilotAccReadback) -> bool:
    speed_kph, speed_mph = cls._observed_speeds(readback)
    delta_kph = speed_kph - action.speed_baseline[0]
    delta_mph = speed_mph - action.speed_baseline[1]
    direction = action.direction
    if delta_kph * direction < 0 or delta_mph * direction < 0:
      return False
    kph_step = delta_kph == direction and delta_mph in (0, direction)
    mph_step = delta_mph == direction and delta_kph in (direction, 2 * direction)
    return ((kph_step or mph_step) and
            cls._speed_progress_allowed(speed_kph, speed_mph, direction, action.targets.speed_mps))

  def _track_engagement(self, engaged: bool, readback_fresh: bool) -> None:
    if not readback_fresh:
      return
    if not engaged:
      if self._stock_acc_engaged:
        self._reengagement_pending = True
      self._stock_acc_engaged = False
      self._action = None
      return
    if self._reengagement_pending:
      self._latched = False
      self._reengagement_pending = False
    self._stock_acc_engaged = True

  @staticmethod
  def _matches_permission(targets: _Targets | None, action: _Action) -> bool:
    if targets is None:
      return False
    if action.button.startswith("distance"):
      return targets.gap_bars == action.targets.gap_bars
    return targets.speed_mps == action.targets.speed_mps

  def _new_speed_action(self, button: str, targets: _Targets, readback: PachypilotAccReadback,
                        direction: int, now_nanos: int) -> str:
    self._action = _Action(button, targets, now_nanos, speed_baseline=self._observed_speeds(readback), direction=direction)
    self._last_sent_ns = now_nanos
    return button

  def _new_gap_action(self, button: str, targets: _Targets, baseline: int, expected: int, now_nanos: int) -> str:
    self._action = _Action(button, targets, now_nanos, baseline=baseline, expected=expected)
    self._last_sent_ns = now_nanos
    return button

  def update(self, CC: structs.CarControl, CS, now_nanos: int, button_ready: bool = True) -> str | None:
    targets, self._targets = self._targets, None
    readback = CS.pachypilot_acc_readback()
    readback_fresh = (readback is not None and 0 <= now_nanos - readback.observed_at_ns <= PACHYPILOT_ACC_READBACK_MAX_AGE_NS and
                      0 < readback.das_4_observed_at_ns <= now_nanos)
    self._track_engagement(CS.out.cruiseState.enabled, readback_fresh)

    manual_release = readback_fresh and (readback.manual_speed_pressed or readback.manual_gap_pressed or
                                         readback.manual_engage_pressed)
    automation_blocked = readback_fresh and (manual_release or readback.manual_cancel_pressed or readback.manual_main_pressed)
    if manual_release:
      # Only fresh, non-echo speed/gap/engage inputs can release an automation latch.
      self._latched = False
      self._action = None

    # ACK monitoring remains active during pause, target revocation/churn, and transmit throttling.
    # A value from an old DAS_4 frame cannot resolve the send, even if other readback fields are fresh.
    if self._action is not None and readback_fresh and not manual_release and readback.das_4_observed_at_ns > self._action.sent_at_ns:
      action = self._action
      if action.speed_baseline is not None:
        observed_speeds = self._observed_speeds(readback)
        if observed_speeds != action.speed_baseline:
          self._action = None
          if not self._valid_speed_ack(action, readback):
            # Opposing, multi-step, or target-crossing motion is not an acknowledgement.
            self._latched = True
      elif readback.follow_distance_bars != action.baseline:
        self._action = None
        if readback.follow_distance_bars != action.expected:
          self._latched = True
      if (self._action is not None and now_nanos - action.sent_at_ns >= PACHYPILOT_ACC_ACK_TIMEOUT_NS and
          action.attempts >= PACHYPILOT_ACC_MAX_ATTEMPTS):
        # Exhaustion is terminal even if the current target changed or permission is absent.
        self._action = None
        self._latched = True

    if not button_ready:
      return None

    stock_acc_ready = (CS.out.cruiseState.enabled and CS.out.cruiseState.available and not CS.out.cruiseState.nonAdaptive and
                       not CS.out.accFaulted)
    if (not pachypilot_acc_enabled(self.CP) or not CC.enabled or CC.cruiseControl.cancel or CC.cruiseControl.resume or
        not stock_acc_ready or CS.out.gasPressed or CS.out.brakePressed or automation_blocked or not readback_fresh):
      # Loss of current permission suppresses TX but never silently resolves an outstanding send.
      return None
    if self._latched:
      return None

    if self._action is not None:
      action = self._action
      if (readback.das_4_observed_at_ns <= action.sent_at_ns or
          now_nanos - action.sent_at_ns < PACHYPILOT_ACC_ACK_TIMEOUT_NS):
        return None
      if not self._matches_permission(targets, action):
        # Keep the unresolved request and its retry budget until matching permission returns.
        return None
      action.attempts += 1
      action.sent_at_ns = now_nanos
      self._last_sent_ns = now_nanos
      return action.button

    if targets is None or (targets.speed_mps is None and targets.gap_bars is None):
      return None
    if self._last_sent_ns is not None and now_nanos - self._last_sent_ns < PACHYPILOT_ACC_COMMAND_INTERVAL_NS:
      return None

    # Speed has deterministic priority; never combine it with a gap function in one frame.
    if targets.speed_mps is not None:
      command = self._speed_command(readback, targets.speed_mps)
      if command is not None:
        button, direction = command
        return self._new_speed_action(button, targets, readback, direction, now_nanos)

    if targets.gap_bars is not None and targets.gap_bars != readback.follow_distance_bars:
      direction = 1 if targets.gap_bars > readback.follow_distance_bars else -1
      button = "distance_inc" if direction > 0 else "distance_dec"
      return self._new_gap_action(button, targets, readback.follow_distance_bars, readback.follow_distance_bars + direction, now_nanos)

    return None
