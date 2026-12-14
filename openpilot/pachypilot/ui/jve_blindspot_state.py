"""Pure blind spot display logic (no raylib), used by jve_blindspot.py. See that file for the jvePilot reference."""
from dataclasses import dataclass

import numpy as np

from opendbc.car.chrysler.values import ChryslerFlags
from openpilot.pachypilot.ui.jve_hud_state import strict_bool, is_supported_platform

MIN_DRAW_DISTANCE = 10.0
MAX_DRAW_DISTANCE = 100.0


@dataclass(frozen=True)
class BlindspotState:
  left: bool = False
  right: bool = False


NONE = BlindspotState()


def has_bsm(CP) -> bool:
  try:
    return bool(int(CP.flags) & ChryslerFlags.HAS_BSM.value)
  except (AttributeError, TypeError, ValueError):
    return False


def compute_blindspot_state(CP, car_state, *, started: bool, received: bool, alive: bool, valid: bool,
                            live_CP=None) -> BlindspotState:
  """Which sides to highlight. Missing, stale, or unexpected input highlights nothing."""
  if not (started is True and received is True and alive is True and valid is True):
    return NONE
  if car_state is None or not is_supported_platform(CP) or not has_bsm(CP):
    return NONE
  if live_CP is not None and (not is_supported_platform(live_CP) or not has_bsm(live_CP) or
                              live_CP.carFingerprint != CP.carFingerprint):
    return NONE

  try:
    can_valid = strict_bool(car_state.canValid)
    can_timeout = strict_bool(car_state.canTimeout)
    left = strict_bool(car_state.leftBlindspot)
    right = strict_bool(car_state.rightBlindspot)
  except AttributeError:
    return NONE

  # BSM_1 is parsed whenever HAS_BSM is set, so its timeout is part of canValid
  if can_valid is not True or can_timeout is not False or left is None or right is None:
    return NONE
  return BlindspotState(left=left, right=right)


def model_inputs_ok(*, started: bool, model_received: bool, model_alive: bool, model_valid: bool,
                    calib_received: bool, calib_valid: bool, calibrated: bool) -> bool:
  """The strip sits on the model's lane lines, projected with the camera calibration.
  Draw only while both are fresh and valid, and calibration has finished."""
  return all(v is True for v in (started, model_received, model_alive, model_valid, calib_received, calib_valid, calibrated))


def _finite_float(value) -> float | None:
  try:
    f = float(value)
  except (TypeError, ValueError):
    return None
  return f if np.isfinite(f) else None


def highlight_max_distance(path_x: np.ndarray, lead_present: bool, lead_d_rel) -> float:
  """Same distance limit as the driving path, as in jvePilot. Returns 0.0 (draw nothing) on bad input."""
  path_x = np.asarray(path_x)
  if path_x.ndim != 1 or path_x.size == 0 or not np.all(np.isfinite(path_x)):
    return 0.0
  max_distance = float(np.clip(path_x[-1], MIN_DRAW_DISTANCE, MAX_DRAW_DISTANCE))
  if lead_present is not False:
    if lead_present is not True:
      return 0.0
    d_rel = _finite_float(lead_d_rel)
    if d_rel is None or d_rel < 0.0:
      return 0.0
    lead_d = d_rel * 2.0
    max_distance = float(np.clip(lead_d - min(lead_d * 0.35, 10.0), 0.0, max_distance))
  return max_distance


def lane_line_ok(line: np.ndarray) -> bool:
  """An (N, 3) line with at least 2 finite points and x never decreasing (the length lookup assumes sorted x)."""
  line = np.asarray(line)
  if line.ndim != 2 or line.shape[0] < 2 or line.shape[1] != 3:
    return False
  if not np.all(np.isfinite(line)):
    return False
  return bool(np.all(np.diff(line[:, 0]) >= 0.0))


def transform_ok(transform: np.ndarray) -> bool:
  t = np.asarray(transform)
  return t.shape == (3, 3) and bool(np.all(np.isfinite(t))) and bool(np.any(t != 0.0))


def rect_ok(x, y, width, height) -> bool:
  w, h = _finite_float(width), _finite_float(height)
  if _finite_float(x) is None or _finite_float(y) is None or w is None or h is None:
    return False
  return w > 0.0 and h > 0.0


def polygon_ok(points: np.ndarray) -> bool:
  p = np.asarray(points)
  return p.ndim == 2 and p.shape[0] >= 3 and p.shape[1] == 2 and bool(np.all(np.isfinite(p)))
