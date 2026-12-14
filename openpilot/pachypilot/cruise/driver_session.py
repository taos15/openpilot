"""Track driver authorization and the driver-set ceiling, not the ACC's automated setting."""

import math

# A physical press must precede the stock engagement edge; neither a held state
# on startup nor an application-requested set/resume can substitute for it.
ENGAGEMENT_WINDOW_NS = 500_000_000
SETTLING_WINDOW_NS = 500_000_000
FRESHNESS_NS = 250_000_000


class DriverCruiseSession:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self._previous_active: bool | None = None
    self._last_time_ns: int | None = None
    self._previous_engage_button: bool | None = None
    self._engage_press_at_ns: int | None = None
    self._read_ceiling_after_ns: int | None = None
    self.ceiling_mps: float | None = None

  def update(
    self, *, now_ns: int, observed_at_ns: int, active: bool, revoked: bool, engage_pressed: bool, speed_pressed: bool, set_speed_mps: float
  ) -> float | None:
    if (
      revoked
      or not 0 <= now_ns - observed_at_ns <= FRESHNESS_NS
      or not math.isfinite(set_speed_mps)
      or (self._last_time_ns is not None and now_ns < self._last_time_ns)
    ):
      self.reset()
      return None

    self._last_time_ns = now_ns
    engage_press = engage_pressed and self._previous_engage_button is False
    self._previous_engage_button = engage_pressed

    if not active:
      if self._previous_active is not False:
        self._engage_press_at_ns = None
      if engage_press and self._previous_active is False:
        self._engage_press_at_ns = observed_at_ns
      self.ceiling_mps = None
      self._read_ceiling_after_ns = None
    elif self._previous_active is False:
      if engage_press:
        self._engage_press_at_ns = observed_at_ns
      if self._engage_press_at_ns is not None and 0 <= observed_at_ns - self._engage_press_at_ns <= ENGAGEMENT_WINDOW_NS:
        self._read_ceiling_after_ns = now_ns + SETTLING_WINDOW_NS
      self._engage_press_at_ns = None

    self._previous_active = active
    if not active or (self.ceiling_mps is None and self._read_ceiling_after_ns is None):
      return None

    if speed_pressed:
      self._read_ceiling_after_ns = now_ns + SETTLING_WINDOW_NS
      return None
    if self._read_ceiling_after_ns is not None:
      if observed_at_ns < self._read_ceiling_after_ns or set_speed_mps <= 0:
        return None
      self.ceiling_mps = set_speed_mps
      self._read_ceiling_after_ns = None
    return self.ceiling_mps
