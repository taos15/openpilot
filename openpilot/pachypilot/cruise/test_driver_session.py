import unittest

from openpilot.pachypilot.cruise.driver_session import DriverCruiseSession, SETTLING_WINDOW_NS


class TestDriverCruiseSession(unittest.TestCase):
  def setUp(self):
    self.session = DriverCruiseSession()

  def tick(self, t, *, active=True, engage=False, speed=False, set_speed=28.0, revoked=False, observed_at=None):
    return self.session.update(
      now_ns=t,
      observed_at_ns=t if observed_at is None else observed_at,
      active=active,
      revoked=revoked,
      engage_pressed=engage,
      speed_pressed=speed,
      set_speed_mps=set_speed,
    )

  def engage(self):
    self.assertIsNone(self.tick(0, active=False))
    self.assertIsNone(self.tick(10, active=False, engage=True))
    self.assertIsNone(self.tick(20, engage=True, speed=True))
    return 20 + SETTLING_WINDOW_NS

  def test_startup_active_is_not_authorization(self):
    self.assertIsNone(self.tick(0, engage=True))
    self.assertIsNone(self.tick(SETTLING_WINDOW_NS, engage=True))

  def test_inactive_to_active_needs_recent_manual_press(self):
    self.tick(0, active=False)
    self.assertIsNone(self.tick(10))
    self.assertIsNone(self.tick(20, engage=True))
    self.assertIsNone(self.tick(SETTLING_WINDOW_NS + 20))

  def test_old_press_cannot_authorize_engagement(self):
    self.tick(0, active=False)
    self.tick(10, active=False, engage=True)
    self.assertIsNone(self.tick(1_000_000_000))
    self.assertIsNone(self.tick(2_000_000_000))

  def test_hold_ceiling_across_automated_speed_changes(self):
    t = self.engage()
    self.assertEqual(self.tick(t), 28.0)
    self.assertEqual(self.tick(t + 20, set_speed=26.0), 28.0)

  def test_new_ceiling_requires_driver_and_settled_readback(self):
    t = self.engage()
    self.assertEqual(self.tick(t), 28.0)
    self.assertIsNone(self.tick(t + 20, speed=True))
    settled = t + 20 + SETTLING_WINDOW_NS
    self.assertIsNone(self.tick(settled, set_speed=25.0, observed_at=settled - 1))
    self.assertEqual(self.tick(settled + 1, set_speed=25.0), 25.0)

  def test_revocation_does_not_restore_session_when_acc_remains_active(self):
    t = self.engage()
    self.assertEqual(self.tick(t), 28.0)
    self.assertIsNone(self.tick(t + 1, revoked=True))
    self.assertIsNone(self.tick(t + 2, engage=True))

  def test_stale_or_future_readback_revokes_session(self):
    t = self.engage()
    self.assertEqual(self.tick(t), 28.0)
    self.assertIsNone(self.tick(t + 1_000_000_000, observed_at=t))
    self.assertIsNone(self.tick(t + 1_000_000_001, observed_at=t + 1_000_000_002))
    self.assertIsNone(self.tick(t + 1_000_000_003))
