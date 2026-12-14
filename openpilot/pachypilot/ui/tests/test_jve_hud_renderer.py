import importlib
import sys
import types
import unittest
from unittest import mock

import raylib_nb as rl

from openpilot.pachypilot.ui.jve_hud_state import AccState, JveHudState, PedalState


class TestSteerAssistRenderer(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    # ui_state pulls in msgq, which is not needed for these drawing-only tests.
    cls.modules = mock.patch.dict(sys.modules, {
      "openpilot.selfdrive.ui.ui_state": types.SimpleNamespace(ui_state=None),
    })
    cls.modules.start()
    sys.modules.pop("openpilot.pachypilot.ui.jve_hud_renderer", None)
    cls.hud = importlib.import_module("openpilot.pachypilot.ui.jve_hud_renderer")

  @classmethod
  def tearDownClass(cls):
    cls.modules.stop()
    sys.modules.pop("openpilot.pachypilot.ui.jve_hud_renderer", None)

  def setUp(self):
    self.drawn_text = []
    fake_rl = types.SimpleNamespace(
      Color=rl.Color, Rectangle=rl.Rectangle, Vector2=rl.Vector2, WHITE=rl.WHITE,
      draw_rectangle_rounded=lambda *args: None,
      draw_rectangle_rounded_lines_ex=lambda *args: None,
      draw_ring=lambda *args: None,
      draw_circle=lambda *args: None,
      draw_text_ex=lambda font, text, pos, size, spacing, color: self.drawn_text.append(text),
    )
    self.rl_patch = mock.patch.object(self.hud, "rl", fake_rl)
    self.rl_patch.start()
    self.tr_patch = mock.patch.object(self.hud, "tr", side_effect=lambda text: text)
    self.tr_patch.start()
    self.measure_patch = mock.patch.object(
      self.hud, "measure_text_cached",
      side_effect=lambda font, text, size: rl.Vector2(len(text) * size * 0.55, size),
    )
    self.measure_patch.start()

  def tearDown(self):
    self.measure_patch.stop()
    self.tr_patch.stop()
    self.rl_patch.stop()

  def make_indicators(self, state):
    indicators = self.hud.JveHudIndicators.__new__(self.hud.JveHudIndicators)
    indicators.state = state
    indicators._font_bold = rl.Font()
    indicators._font_semi_bold = rl.Font()
    indicators._mici_alpha = self.hud.FirstOrderFilter(1.0, 0.1, 1 / self.hud.gui_app.target_fps)
    return indicators

  def test_full_layout_has_distinct_acc_ready_and_steer_assist_text(self):
    indicators = self.make_indicators(JveHudState(acc=AccState.READY, steer_assist=True))
    indicators.draw_full(0, 0, 200)
    self.assertEqual(self.drawn_text, ["ACC", "READY", self.hud.STEER_ASSIST_TEXT])
    self.assertEqual(self.hud.STEER_ASSIST_TEXT, "STEER ASSIST")
    self.assertNotIn("AUTO", self.drawn_text)

  def test_mici_layout_has_text_and_pedal_stacks_below_it(self):
    indicators = self.make_indicators(JveHudState(acc=AccState.READY, pedal=PedalState.GAS, steer_assist=True))
    indicators.draw_mici(rl.Rectangle(0, 0, 400, 240), True)
    self.assertEqual(self.drawn_text, ["ACC READY", self.hud.STEER_ASSIST_TEXT, "GAS"])

  def test_alert_overlay_hides_mici_status_immediately(self):
    indicators = self.make_indicators(JveHudState(acc=AccState.READY, steer_assist=True))
    indicators._mici_alpha.x = 1.0
    indicators.draw_mici(rl.Rectangle(0, 0, 400, 240), False)
    self.assertEqual(self.drawn_text, [])
    self.assertEqual(indicators._mici_alpha.x, 0.0)

  def test_uncertain_state_draws_no_active_status(self):
    indicators = self.make_indicators(JveHudState(acc=AccState.READY, steer_assist=False))
    indicators.draw_full(0, 0, 200)
    self.assertNotIn(self.hud.STEER_ASSIST_TEXT, self.drawn_text)
    self.drawn_text.clear()
    indicators.draw_mici(rl.Rectangle(0, 0, 400, 240), True)
    self.assertNotIn(self.hud.STEER_ASSIST_TEXT, self.drawn_text)


if __name__ == "__main__":
  unittest.main()
