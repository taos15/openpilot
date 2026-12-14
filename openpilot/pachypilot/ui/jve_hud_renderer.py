"""Read-only PachyPilot HUD indicators for the full-size and mici onroad HUDs.

Display only: reads ui_state, draws, and never sends messages, writes params, or
handles input. See jve_hud_state.py for the jvePilot reference and gating rules.
"""
import raylib_nb as rl

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.pachypilot.ui.jve_hud_state import HIDDEN, AccState, JveHudState, PedalState, compute_hud_state, tint_rgba
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached

# ACTIVE uses the stock engaged green. READY uses jvePilot yellow: ACC is armed
# but not holding speed. OFF stays quiet grey.
ACC_COLORS: dict[AccState, rl.Color] = {
  AccState.ACTIVE: rl.Color(128, 216, 166, 255),
  AccState.READY: rl.Color(255, 200, 0, 255),
  AccState.OFF: rl.Color(166, 166, 166, 255),
}
ACC_BG_ALPHA = {AccState.ACTIVE: 64, AccState.READY: 46, AccState.OFF: 0}
ACC_WORDS = {AccState.ACTIVE: "ACTIVE", AccState.READY: "READY", AccState.OFF: "OFF"}
STEER_ASSIST_TEXT = "STEER ASSIST"
STEER_ASSIST_COLOR = rl.Color(128, 216, 166, 255)

BOX_BG = rl.Color(0, 0, 0, 166)
BOX_BORDER = rl.Color(255, 255, 255, 75)
LABEL_GREY = rl.Color(166, 166, 166, 255)

# full-size layout, lined up under the stock MAX box
FULL_GAP = 18
FULL_HEIGHT = 104
FULL_LABEL_SIZE = 28
FULL_WORD_SIZE = 38
FULL_STEER_GAP = 10
FULL_STEER_HEIGHT = 64
FULL_STEER_TEXT_SIZE = 26

# mici layout, top-right of the camera view, left of the confidence ball column
MICI_RIGHT_INSET = 58
MICI_TOP = 10
MICI_HEIGHT = 38
MICI_PAD_X = 12
MICI_DOT = 5
MICI_TEXT_SIZE = 24
MICI_GAP = 6

PEDAL_WORDS = {PedalState.GAS: "GAS", PedalState.BRAKE: "BRAKE"}


def _rgba(c: rl.Color) -> tuple[int, int, int, int]:
  return (c.r, c.g, c.b, c.a)


def _with_alpha(c: rl.Color, alpha: float) -> rl.Color:
  return rl.Color(c.r, c.g, c.b, max(0, min(255, int(c.a * alpha))))


def pedal_color(pedal: PedalState, alpha: float = 1.0) -> rl.Color | None:
  if pedal not in (PedalState.GAS, PedalState.BRAKE):
    return None
  r, g, b, a = tint_rgba((255, 255, 255, 255), pedal, 1.0)
  return rl.Color(r, g, b, int(a * alpha))


class JveHudIndicators:
  def __init__(self):
    self.state: JveHudState = HIDDEN
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._mici_alpha = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

  def update(self) -> None:
    sm = ui_state.sm
    received = ui_state.received_since_started("carState")
    live_CP = sm["carParams"] if ui_state.received_since_started("carParams") else None
    lateral_services = ("selfdriveState", "carControl")
    lateral_received = all(ui_state.received_since_started(service) for service in lateral_services)
    lateral_alive = all(sm.alive[service] for service in lateral_services)
    lateral_valid = all(sm.valid[service] for service in lateral_services)
    self.state = compute_hud_state(
      ui_state.CP, sm["carState"] if received else None,
      started=ui_state.started, received=received,
      alive=sm.alive["carState"], valid=sm.valid["carState"],
      live_CP=live_CP,
      selfdrive_state=sm["selfdriveState"] if lateral_received else None,
      car_control=sm["carControl"] if lateral_received else None,
      lateral_received=lateral_received, lateral_alive=lateral_alive, lateral_valid=lateral_valid,
    )

  def speed_color(self, base: rl.Color) -> rl.Color:
    """Current speed color, tinted for gas or brake like jvePilot."""
    if not self.state.show_pedal:
      return base
    r, g, b, a = tint_rgba(_rgba(base), self.state.pedal)
    return rl.Color(r, g, b, a)

  # full-size UI

  def draw_full(self, x: float, y: float, width: float) -> None:
    """ACC box directly under the MAX box, same width and styling."""
    acc = self.state.acc
    if not self.state.show_acc:
      return

    rect = rl.Rectangle(x, y + FULL_GAP, width, FULL_HEIGHT)
    color = ACC_COLORS[acc]
    rl.draw_rectangle_rounded(rect, 0.35, 10, BOX_BG)
    if ACC_BG_ALPHA[acc]:
      rl.draw_rectangle_rounded(rect, 0.35, 10, _with_alpha(color, ACC_BG_ALPHA[acc] / 255))
    border = BOX_BORDER if acc == AccState.OFF else _with_alpha(color, 0.85)
    rl.draw_rectangle_rounded_lines_ex(rect, 0.35, 10, 6 if acc != AccState.OFF else 4, border)

    label = tr("ACC")
    label_w = measure_text_cached(self._font_semi_bold, label, FULL_LABEL_SIZE).x
    rl.draw_text_ex(self._font_semi_bold, label, rl.Vector2(x + (width - label_w) / 2, rect.y + 14),
                    FULL_LABEL_SIZE, 0, LABEL_GREY)

    word = tr(ACC_WORDS[acc])
    size = FULL_WORD_SIZE
    word_w = measure_text_cached(self._font_bold, word, size).x
    while word_w > width - 24 and size > 24:
      size -= 2
      word_w = measure_text_cached(self._font_bold, word, size).x
    rl.draw_text_ex(self._font_bold, word, rl.Vector2(x + (width - word_w) / 2, rect.y + 50 + (FULL_WORD_SIZE - size) / 2),
                    size, 0, color if acc != AccState.OFF else LABEL_GREY)

    if self.state.show_steer_assist:
      steer_rect = rl.Rectangle(x, rect.y + FULL_HEIGHT + FULL_STEER_GAP, width, FULL_STEER_HEIGHT)
      rl.draw_rectangle_rounded(steer_rect, 0.35, 10, BOX_BG)
      rl.draw_rectangle_rounded(steer_rect, 0.35, 10, _with_alpha(STEER_ASSIST_COLOR, 64 / 255))
      rl.draw_rectangle_rounded_lines_ex(steer_rect, 0.35, 10, 5, _with_alpha(STEER_ASSIST_COLOR, 0.85))
      text = tr(STEER_ASSIST_TEXT)
      size = FULL_STEER_TEXT_SIZE
      text_w = measure_text_cached(self._font_bold, text, size).x
      while text_w > width - 24 and size > 20:
        size -= 2
        text_w = measure_text_cached(self._font_bold, text, size).x
      rl.draw_text_ex(self._font_bold, text,
                      rl.Vector2(x + (width - text_w) / 2, steer_rect.y + (FULL_STEER_HEIGHT - size) / 2),
                      size, 0, STEER_ASSIST_COLOR)

  # mici UI

  def draw_mici(self, rect: rl.Rectangle, can_draw: bool) -> None:
    """Compact chips at the top right. Hidden at once while an alert owns the top of the view."""
    if not can_draw:
      # stock alerts draw before the HUD on mici, so never paint over them
      self._mici_alpha.x = 0.0
      return
    alpha = self._mici_alpha.update(1.0)
    if alpha < 1e-2:
      return

    state = self.state
    right = rect.x + rect.width - MICI_RIGHT_INSET

    if state.show_acc:
      acc = state.acc
      color = ACC_COLORS[acc]
      text = f"{tr('ACC')} {tr(ACC_WORDS[acc])}"
      text_size = measure_text_cached(self._font_semi_bold, text, MICI_TEXT_SIZE)
      chip_w = MICI_PAD_X * 2 + MICI_DOT * 2 + 8 + text_size.x
      chip = rl.Rectangle(right - chip_w, rect.y + MICI_TOP, chip_w, MICI_HEIGHT)

      rl.draw_rectangle_rounded(chip, 1.0, 10, _with_alpha(BOX_BG, alpha))
      if ACC_BG_ALPHA[acc]:
        rl.draw_rectangle_rounded(chip, 1.0, 10, _with_alpha(color, alpha * ACC_BG_ALPHA[acc] / 255))
      dot_x = chip.x + MICI_PAD_X + MICI_DOT
      dot_y = chip.y + MICI_HEIGHT / 2
      if acc == AccState.OFF:
        rl.draw_ring(rl.Vector2(dot_x, dot_y), MICI_DOT - 2, MICI_DOT, 0, 360, 24, _with_alpha(color, alpha))
      else:
        rl.draw_circle(int(dot_x), int(dot_y), MICI_DOT, _with_alpha(color, alpha))
      text_color = color if acc != AccState.OFF else LABEL_GREY
      rl.draw_text_ex(self._font_semi_bold, text,
                      rl.Vector2(dot_x + MICI_DOT + 8, chip.y + (MICI_HEIGHT - text_size.y) / 2),
                      MICI_TEXT_SIZE, 0, _with_alpha(text_color, alpha))

    if state.show_steer_assist:
      text = tr(STEER_ASSIST_TEXT)
      text_size = measure_text_cached(self._font_semi_bold, text, MICI_TEXT_SIZE)
      chip_w = MICI_PAD_X * 2 + text_size.x
      top = rect.y + MICI_TOP + (MICI_HEIGHT + MICI_GAP if state.show_acc else 0)
      chip = rl.Rectangle(right - chip_w, top, chip_w, MICI_HEIGHT)
      rl.draw_rectangle_rounded(chip, 1.0, 10, _with_alpha(BOX_BG, alpha))
      rl.draw_rectangle_rounded(chip, 1.0, 10, _with_alpha(STEER_ASSIST_COLOR, alpha * 64 / 255))
      rl.draw_rectangle_rounded_lines_ex(chip, 1.0, 10, 2, _with_alpha(STEER_ASSIST_COLOR, alpha * 0.85))
      rl.draw_text_ex(self._font_semi_bold, text,
                      rl.Vector2(chip.x + MICI_PAD_X, chip.y + (MICI_HEIGHT - text_size.y) / 2),
                      MICI_TEXT_SIZE, 0, _with_alpha(STEER_ASSIST_COLOR, alpha))

    # pedal: mici has no current-speed readout to tint, so show a small labeled chip below
    color = pedal_color(state.pedal, alpha) if state.show_pedal else None
    if color is not None:
      text = tr(PEDAL_WORDS[state.pedal])
      text_size = measure_text_cached(self._font_semi_bold, text, MICI_TEXT_SIZE)
      pedal_w = MICI_PAD_X * 2 + text_size.x
      chips_above = int(state.show_acc) + int(state.show_steer_assist)
      top = rect.y + MICI_TOP + chips_above * (MICI_HEIGHT + MICI_GAP)
      chip = rl.Rectangle(right - pedal_w, top, pedal_w, MICI_HEIGHT)
      rl.draw_rectangle_rounded(chip, 1.0, 10, color)
      rl.draw_text_ex(self._font_semi_bold, text,
                      rl.Vector2(chip.x + MICI_PAD_X, chip.y + (MICI_HEIGHT - text_size.y) / 2),
                      MICI_TEXT_SIZE, 0, _with_alpha(rl.WHITE, alpha))
