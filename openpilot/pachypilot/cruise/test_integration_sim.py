"""Synthetic tests for the simulation-only fake Pacifica ACC integration."""

import unittest

from openpilot.pachypilot.cruise.integration_sim import (
  FakeAccTargetStatus,
  FakePacificaAcc,
  IntegrationConfig,
  IntegrationStatus,
  PacificaCruiseIntegration,
  TargetApplicationStatus,
)
from openpilot.pachypilot.cruise.policy import CruisePolicy, CruisePolicyConfig
from openpilot.pachypilot.replay.policy import AutoFollowConfig, EngagementGuardConfig
from openpilot.pachypilot.replay.reference import JveFutureConfig, JveHybridConfig


def make_policy() -> CruisePolicy:
  return CruisePolicy(
    CruisePolicyConfig(
      hybrid=JveHybridConfig(
        future=JveFutureConfig(
          acceleration_extension_horizon_s=4.0,
          max_future_accel_mps=10 * 0.44704,
          max_future_decel_mps=3 * 0.44704,
          planner_speed_bias_mps=0.5 / 3.6,
          coast_decel_mps=3 * 0.44704,
        ),
        decrease_hysteresis_mps=0.75 * 0.44704,
        display_round_to_unit=1.0,
        display_unit_mps=1.0,
        minimum_set_speed_mps=5.0,
        eco=None,
      ),
      auto_follow=AutoFollowConfig(speed_bands_mps=(10.0, 20.0, 30.0), lock_release_distance_mps=2.0),
      engagement=EngagementGuardConfig(max_policy_input_age_s=1.0, max_engagement_observation_age_s=1.0),
    )
  )


def make_integration(*, max_target_attempts=3):
  acc = FakePacificaAcc()
  integration = PacificaCruiseIntegration(
    make_policy(),
    acc,
    IntegrationConfig(max_readback_age_s=0.5, max_target_attempts=max_target_attempts),
  )
  return acc, integration


def step(integration, now_s, *, planner_speed=30.0, fresh_readback=True):
  return integration.step(
    now_s,
    planner_speeds_mps=(planner_speed, planner_speed),
    planner_accels_mps2=(0.0, 0.0),
    allow_throttle=True,
    fresh_readback=fresh_readback,
  )


class FakeAccIntegrationTest(unittest.TestCase):
  def test_no_startup_engagement_or_targets(self):
    acc, integration = make_integration()
    result = step(integration, 1.0)

    self.assertEqual(IntegrationStatus.INACTIVE, result.status)
    self.assertFalse(acc.acc_engaged)
    self.assertEqual(20.0, acc.current_set_speed_mps)
    self.assertEqual(0, acc.follow_distance_bars)
    self.assertEqual(0, acc.command_attempts)

  def test_manual_engagement_applies_policy_speed_and_gap_end_to_end(self):
    acc, integration = make_integration()
    self.assertTrue(acc.driver_engage(1.0))

    result = step(integration, 1.0)
    self.assertEqual(IntegrationStatus.APPLIED, result.status)
    self.assertEqual(TargetApplicationStatus.APPLIED, result.set_speed)
    self.assertEqual(TargetApplicationStatus.APPLIED, result.auto_follow)
    self.assertEqual(30.0, result.decision.set_speed.target.target_mps)
    self.assertEqual(2, result.decision.auto_follow.target.target_bars)
    self.assertEqual(30.0, acc.current_set_speed_mps)
    self.assertEqual(2, acc.follow_distance_bars)

    settled = step(integration, 1.1)
    self.assertEqual(IntegrationStatus.NO_CHANGE, settled.status)
    self.assertEqual(TargetApplicationStatus.ALREADY_APPLIED, settled.set_speed)
    self.assertEqual(TargetApplicationStatus.ALREADY_APPLIED, settled.auto_follow)

    acc.set_vehicle_speed(31.0)
    changed = step(integration, 1.2, planner_speed=35.0)
    self.assertEqual(IntegrationStatus.APPLIED, changed.status)
    self.assertEqual(35.0, acc.current_set_speed_mps)
    self.assertEqual(3, acc.follow_distance_bars)

  def test_driver_overrides_win_over_pending_targets(self):
    acc, integration = make_integration()
    acc.application_enabled = False
    acc.driver_engage(1.0)
    self.assertEqual(IntegrationStatus.PENDING, step(integration, 1.0).status)

    acc.application_enabled = True
    acc.set_driver_overrides(gas=True, follow=True)
    overridden = step(integration, 1.1)
    self.assertEqual(IntegrationStatus.DRIVER_OVERRIDE, overridden.status)
    self.assertEqual(TargetApplicationStatus.NOT_REQUESTED, overridden.set_speed)
    self.assertEqual(TargetApplicationStatus.NOT_REQUESTED, overridden.auto_follow)
    self.assertEqual(20.0, acc.current_set_speed_mps)
    self.assertEqual(0, acc.follow_distance_bars)

    acc.set_driver_overrides(gas=False, follow=False)
    resumed = step(integration, 1.2)
    self.assertEqual(IntegrationStatus.APPLIED, resumed.status)
    self.assertEqual(30.0, acc.current_set_speed_mps)
    self.assertEqual(2, acc.follow_distance_bars)

  def test_brake_and_cancel_win_over_pending_and_require_manual_reengagement(self):
    for interruption in ("brake", "cancel"):
      with self.subTest(interruption=interruption):
        acc, integration = make_integration()
        acc.application_enabled = False
        acc.driver_engage(1.0)
        self.assertEqual(IntegrationStatus.PENDING, step(integration, 1.0).status)

        acc.application_enabled = True
        if interruption == "brake":
          acc.driver_brake(1.1)
        else:
          acc.driver_cancel(1.1)
        interrupted = step(integration, 1.1)
        self.assertEqual(IntegrationStatus.INACTIVE, interrupted.status)
        self.assertFalse(acc.acc_engaged)
        self.assertEqual(20.0, acc.current_set_speed_mps)
        self.assertEqual(0, acc.follow_distance_bars)
        self.assertEqual(1, acc.command_attempts)

        if interruption == "brake":
          acc.driver_brake(1.2, pressed=False)
        still_inactive = step(integration, 1.2)
        self.assertEqual(IntegrationStatus.INACTIVE, still_inactive.status)
        self.assertFalse(acc.acc_engaged)
        self.assertEqual(20.0, acc.current_set_speed_mps)
        self.assertEqual(1, acc.command_attempts)

        acc.driver_engage(1.3)
        reengaged = step(integration, 1.3)
        self.assertEqual(IntegrationStatus.APPLIED, reengaged.status)
        self.assertEqual(30.0, acc.current_set_speed_mps)
        self.assertEqual(2, acc.follow_distance_bars)

  def test_common_manual_override_clears_pending_without_disengaging(self):
    acc, integration = make_integration()
    acc.application_enabled = False
    acc.driver_engage(1.0)
    self.assertEqual(IntegrationStatus.PENDING, step(integration, 1.0).status)

    acc.application_enabled = True
    acc.set_driver_overrides(manual=True)
    paused = step(integration, 1.1)
    self.assertEqual(IntegrationStatus.PAUSED, paused.status)
    self.assertTrue(acc.acc_engaged)
    self.assertEqual(20.0, acc.current_set_speed_mps)
    self.assertEqual(0, acc.follow_distance_bars)
    self.assertEqual(1, acc.command_attempts)

  def test_stale_readback_pauses_without_applying_pending_target(self):
    acc, integration = make_integration()
    acc.application_enabled = False
    acc.driver_engage(1.0)
    self.assertEqual(IntegrationStatus.PENDING, step(integration, 1.0).status)

    acc.application_enabled = True
    stale = step(integration, 1.6, fresh_readback=False)
    self.assertEqual(IntegrationStatus.PAUSED, stale.status)
    self.assertEqual(20.0, acc.current_set_speed_mps)
    self.assertEqual(0, acc.follow_distance_bars)
    self.assertEqual(1, acc.command_attempts)

    recovered = step(integration, 1.7)
    self.assertEqual(IntegrationStatus.APPLIED, recovered.status)
    self.assertEqual(30.0, acc.current_set_speed_mps)
    self.assertEqual(2, acc.follow_distance_bars)

  def test_unapplied_target_fails_after_bounded_attempts_and_stops(self):
    acc, integration = make_integration(max_target_attempts=2)
    acc.application_enabled = False
    acc.driver_engage(1.0)

    first = step(integration, 1.0)
    self.assertEqual(IntegrationStatus.PENDING, first.status)
    self.assertEqual(TargetApplicationStatus.PENDING, first.set_speed)
    self.assertEqual(TargetApplicationStatus.PENDING, first.auto_follow)

    second = step(integration, 1.1)
    self.assertEqual(IntegrationStatus.TARGET_UNAPPLIED, second.status)
    self.assertEqual(TargetApplicationStatus.UNAPPLIED, second.set_speed)
    self.assertEqual(TargetApplicationStatus.UNAPPLIED, second.auto_follow)
    self.assertEqual(2, acc.command_attempts)

    third = step(integration, 1.2)
    self.assertEqual(IntegrationStatus.TARGET_UNAPPLIED, third.status)
    self.assertEqual(2, acc.command_attempts)
    self.assertEqual(20.0, acc.current_set_speed_mps)
    self.assertEqual(0, acc.follow_distance_bars)


class FakeAccDriverPrecedenceTest(unittest.TestCase):
  def test_fake_interface_independently_rejects_targets_on_driver_input(self):
    for action in ("override", "brake", "cancel"):
      with self.subTest(action=action):
        acc = FakePacificaAcc()
        acc.driver_engage(1.0)
        if action == "override":
          acc.set_driver_overrides(gas=True, follow=True)
        elif action == "brake":
          acc.driver_brake(1.1)
        else:
          acc.driver_cancel(1.1)

        result = acc.request_targets(set_speed_mps=30.0, follow_distance_bars=2)
        self.assertEqual(FakeAccTargetStatus.DRIVER_PREEMPTED, result.set_speed)
        self.assertEqual(FakeAccTargetStatus.DRIVER_PREEMPTED, result.auto_follow)
        self.assertEqual(20.0, acc.current_set_speed_mps)
        self.assertEqual(0, acc.follow_distance_bars)

  def test_disengaged_fake_interface_cannot_be_engaged_by_target_request(self):
    acc = FakePacificaAcc()
    result = acc.request_targets(set_speed_mps=30.0, follow_distance_bars=2)

    self.assertEqual(FakeAccTargetStatus.DRIVER_PREEMPTED, result.set_speed)
    self.assertEqual(FakeAccTargetStatus.DRIVER_PREEMPTED, result.auto_follow)
    self.assertFalse(acc.acc_engaged)
    self.assertEqual(20.0, acc.current_set_speed_mps)
    self.assertEqual(0, acc.follow_distance_bars)


if __name__ == "__main__":
  unittest.main()
