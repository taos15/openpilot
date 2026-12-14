"""Read-only blind spot lane highlight, shared by the full-size and mici model renderers.

Display only. Nothing here sends messages, writes params, or changes engagement,
controls, alerts, or settings.

jvePilot reference (github.com/j-vanetten/openpilot, yellow branch, e72ca1ac,
selfdrive/ui/qt/onroad/model.cc drawBlindspotPoly/drawBlindspotLines):
  * When carState.leftBlindspot / rightBlindspot is set, the adjacent lane line
    (modelV2.laneLines[1] left, [2] right) is overdrawn as a red strip 0.2 m to
    each side of the line, out to the same distance as the driving path (shorter
    when there is a lead). The strip uses a red gradient that fades with
    distance: alpha 200 near, 100 mid, 0 far.

Differences from jvePilot, kept on purpose:
  * jvePilot's "Blindspot Lane Highlight" toggle uses the same
    jvePilot.settings.blindspotHighlight param here, persistent and on by default.
    It controls display only and is read at most once a second while onroad.
  * Fails closed. It only draws on the known Pacifica Hybrid platform, only when
    CarParams says the car has blind spot sensors (ChryslerFlags.HAS_BSM), and
    only while carState is fresh and its CAN data is valid. It also needs
    modelV2 received since start, alive and valid, and extrinsicsCalibration
    received since start, valid and calibrated. Path, lead, lane line,
    transform, rect and projected points must all be finite and well formed.
    When any of that is missing, stale or bad, nothing is drawn. Nothing drawn
    never means the lane is clear: there is no "clear" indication at all.
"""
import numpy as np
import raylib_nb as rl

from openpilot.cereal import log
from openpilot.pachypilot.ui.jve_blindspot_state import (
  NONE, BlindspotState, compute_blindspot_state, highlight_max_distance, lane_line_ok, model_inputs_ok, polygon_ok, rect_ok, transform_ok,
)
from openpilot.pachypilot.ui.jve_settings import DisplayPreferences
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.polygon import Gradient, draw_polygon

CALIBRATED = log.ExtrinsicsCalibration.Status.calibrated
STRIP_HALF_WIDTH = 0.2  # m to each side of the lane line, as in jvePilot
LEFT_LANE_LINE, RIGHT_LANE_LINE = 1, 2

# jvePilot gradient, near to far
BLINDSPOT_COLORS = [rl.Color(255, 0, 0, 200), rl.Color(255, 0, 0, 200), rl.Color(255, 0, 0, 100),
                    rl.Color(255, 0, 0, 100), rl.Color(255, 0, 0, 0)]
BLINDSPOT_STOPS = [0.0, 0.2, 0.4, 0.8, 1.0]


def strip_gradient(points: np.ndarray, rect: rl.Rectangle) -> Gradient | None:
  """Vertical gradient from the near (bottom) end of the strip to its far (top) end, in rect units."""
  if points.shape[0] < 3 or rect.height <= 0:
    return None
  near_y, far_y = float(points[:, 1].max()), float(points[:, 1].min())
  if near_y - far_y < 1.0:
    return None
  return Gradient(start=(0.0, (near_y - rect.y) / rect.height), end=(0.0, (far_y - rect.y) / rect.height),
                  colors=BLINDSPOT_COLORS, stops=BLINDSPOT_STOPS)


class BlindspotHighlighter:
  def __init__(self):
    self.state: BlindspotState = NONE
    self._preferences = DisplayPreferences()

  def update(self) -> None:
    sm = ui_state.sm
    received = ui_state.received_since_started("carState")
    live_CP = sm["carParams"] if ui_state.received_since_started("carParams") else None
    self.state = compute_blindspot_state(
      ui_state.CP, sm["carState"] if received else None,
      started=ui_state.started, received=received,
      alive=sm.alive["carState"], valid=sm.valid["carState"],
      live_CP=live_CP,
    )

  def _model_inputs_ok(self) -> bool:
    sm = ui_state.sm
    calib_received = ui_state.received_since_started("extrinsicsCalibration")
    calibrated = calib_received and sm["extrinsicsCalibration"].calStatus == CALIBRATED
    return model_inputs_ok(
      started=ui_state.started,
      model_received=ui_state.received_since_started("modelV2"),
      model_alive=sm.alive["modelV2"], model_valid=sm.valid["modelV2"],
      calib_received=calib_received, calib_valid=sm.valid["extrinsicsCalibration"],
      calibrated=calibrated,
    )

  def draw(self, renderer, lead, offset: np.ndarray) -> None:
    """Overdraw the adjacent lane line(s) on a stock ModelRenderer. Call after its lane lines and path are drawn.
    Reads the renderer's state and draws on top. It never changes the renderer."""
    self._preferences.refresh()
    if not self._preferences.blindspot_highlight:
      self.state = NONE
      return
    self.update()
    sides =[i for i, on in ((LEFT_LANE_LINE, self.state.left), (RIGHT_LANE_LINE, self.state.right)) if on]
    if not sides:
      return
    if not self._model_inputs_ok():
      return

    rect = renderer._rect
    offset = np.asarray(offset, dtype=np.float32)
    if not rect_ok(rect.x, rect.y, rect.width, rect.height) or offset.shape != (2,) or not np.all(np.isfinite(offset)):
      return
    if not transform_ok(renderer._car_space_transform):
      return

    path = renderer._path.raw_points
    if not lane_line_ok(path):
      return
    lead_present, lead_d_rel = False, 0.0
    if lead is not None:
      lead_present = lead.present
      if lead_present is True:
        lead_d_rel = lead.dRel
    max_distance = highlight_max_distance(path[:, 0], lead_present, lead_d_rel)
    if not max_distance > 0.0:
      return

    for i in sides:
      line = renderer._lane_lines[i].raw_points
      if not lane_line_ok(line):
        continue
      max_idx = renderer._get_path_length_idx(line[:, 0], max_distance)
      pts = renderer._map_line_to_polygon(line, STRIP_HALF_WIDTH, 0.0, max_idx, max_distance)
      if not polygon_ok(pts):
        continue
      pts = pts + offset
      gradient = strip_gradient(pts, rect)
      if gradient is not None:
        draw_polygon(rect, pts, gradient=gradient)
