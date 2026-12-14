import math
import unittest

from openpilot.pachypilot.replay.policy import (
  AutoFollowAction,
  AutoFollowConfig,
  AutoFollowPolicy,
  EngagementGuardConfig,
  ManualAccEngagementGuard,
  ReplayDecisionModel,
  ReplayEligibility,
  ReplaySample,
  SetSpeedAction,
  SetSpeedConfig,
  SetSpeedPolicy,
)


def make_sample(**overrides) -> ReplaySample:
  values = {
    "driver_set_speed_mps": 30.0,
    "planner_speed_mps": 30.0,
    "current_set_speed_mps": 30.0,
    "vehicle_speed_mps": 15.0,
    "policy_observed_at_s": 10.0,
    "engagement_observed_at_s": 10.0,
    "replayed_at_s": 10.5,
    "factory_acc_ready": True,
    "acc_engaged": True,
    "manual_engagement_observed": False,
    "auto_follow_enabled": True,
    "follow_distance_bars": 1,
    "manual_override": False,
    "driver_stop": False,
    "driver_cancelled": False,
    "brake_pressed": False,
    "driver_monitor_ok": True,
    "faulted": False,
    "critical_dm_disengagement_observed": False,
    "critical_fault_disengagement_observed": False,
    "reconnected": False,
  }
  values.update(overrides)
  return ReplaySample(**values)


def make_decision_sample(**overrides) -> ReplaySample:
  values = {
    "planner_speed_mps": 40.0,
    "current_set_speed_mps": 20.0,
    "vehicle_speed_mps": 25.0,
    "follow_distance_bars": 0,
    "manual_engagement_observed": True,
  }
  values.update(overrides)
  return make_sample(**values)


def replace_dict(values, field, value):
  result = dict(values)
  result[field] = value
  return result


class SetSpeedConfigTest(unittest.TestCase):
  def test_rejects_invalid_configuration(self):
    valid = {
      "speed_step_mps": 1.0,
      "minimum_set_speed_mps": 20.0,
      "decrease_hysteresis_mps": 2.0,
    }
    for field, value in (
      ("speed_step_mps", 0.0),
      ("speed_step_mps", -1.0),
      ("minimum_set_speed_mps", -1.0),
      ("decrease_hysteresis_mps", math.nan),
    ):
      with self.subTest(field=field, value=value), self.assertRaises(ValueError):
        SetSpeedConfig(**replace_dict(valid, field, value))


class SetSpeedPolicyTest(unittest.TestCase):
  def setUp(self):
    self.config = SetSpeedConfig(speed_step_mps=1.0, minimum_set_speed_mps=20.0, decrease_hysteresis_mps=2.0)
    self.policy = SetSpeedPolicy(self.config)

  def seed_target(self, target_mps=30.0):
    self.assertIsNone(self.policy.decide(make_sample(planner_speed_mps=target_mps, current_set_speed_mps=target_mps)))

  def test_increase_is_capped_by_driver_selected_ceiling(self):
    advisory = self.policy.decide(make_sample(driver_set_speed_mps=25.0, planner_speed_mps=40.0, current_set_speed_mps=20.0))
    assert advisory is not None
    self.assertEqual(SetSpeedAction.INCREASE, advisory.action)
    self.assertEqual(25.0, advisory.target_mps)

  def test_decrease_requires_crossing_hysteresis(self):
    self.seed_target()
    self.assertIsNone(self.policy.decide(make_sample(planner_speed_mps=29.0)))
    advisory = self.policy.decide(make_sample(planner_speed_mps=27.0))
    assert advisory is not None
    self.assertEqual(SetSpeedAction.DECREASE, advisory.action)
    self.assertEqual(27.0, advisory.target_mps)

  def test_no_decrease_below_configured_minimum(self):
    self.seed_target()
    self.assertIsNone(self.policy.decide(make_sample(planner_speed_mps=10.0, current_set_speed_mps=20.0)))

  def test_target_is_floored_to_display_step(self):
    self.assertIsNone(self.policy.decide(make_sample(planner_speed_mps=25.9, current_set_speed_mps=25.0)))
    advisory = self.policy.decide(make_sample(planner_speed_mps=26.0, current_set_speed_mps=25.0))
    assert advisory is not None
    self.assertEqual(SetSpeedAction.INCREASE, advisory.action)
    self.assertEqual(26.0, advisory.target_mps)

  def test_reset_clears_target_filter(self):
    self.seed_target()
    self.policy.reset()
    self.assertIsNone(self.policy.decide(make_sample(planner_speed_mps=29.0, current_set_speed_mps=29.0)))


class AutoFollowConfigTest(unittest.TestCase):
  def test_rejects_invalid_configuration(self):
    valid = {
      "speed_bands_mps": (10.0, 20.0, 30.0),
      "lock_release_distance_mps": 2.0,
    }
    cases = (
      ("speed_bands_mps", (10.0, 20.0)),
      ("speed_bands_mps", (10.0, 10.0, 30.0)),
      ("speed_bands_mps", (10.0, 30.0, 20.0)),
      ("speed_bands_mps", (10.0, math.nan, 30.0)),
      ("lock_release_distance_mps", -1.0),
    )
    for field, value in cases:
      with self.subTest(field=field, value=value), self.assertRaises(ValueError):
        AutoFollowConfig(**replace_dict(valid, field, value))


class AutoFollowPolicyTest(unittest.TestCase):
  def setUp(self):
    self.config = AutoFollowConfig(speed_bands_mps=(10.0, 20.0, 30.0), lock_release_distance_mps=2.0)
    self.policy = AutoFollowPolicy(self.config)

  def test_speed_bands_and_exact_crossovers(self):
    cases = (
      (9.9, 1, AutoFollowAction.DECREASE, 0),
      (10.0, 0, AutoFollowAction.INCREASE, 1),
      (19.9, 2, AutoFollowAction.DECREASE, 1),
      (20.0, 1, AutoFollowAction.INCREASE, 2),
      (29.9, 3, AutoFollowAction.DECREASE, 2),
      (30.0, 2, AutoFollowAction.INCREASE, 3),
    )
    for speed, current, action, target in cases:
      with self.subTest(speed=speed, current=current):
        policy = AutoFollowPolicy(self.config)
        advisory = policy.decide(make_sample(vehicle_speed_mps=speed, follow_distance_bars=current))
        assert advisory is not None
        self.assertEqual(action, advisory.action)
        self.assertEqual(target, advisory.target_bars)

  def test_advisory_targets_band_but_requests_only_one_directional_step(self):
    advisory = self.policy.decide(make_sample(vehicle_speed_mps=25.0, follow_distance_bars=0))
    assert advisory is not None
    self.assertEqual(AutoFollowAction.INCREASE, advisory.action)
    self.assertEqual(2, advisory.target_bars)

  def test_nonzero_lock_suppresses_nearby_downward_transition(self):
    advisory = self.policy.decide(make_sample(vehicle_speed_mps=11.0, follow_distance_bars=0))
    assert advisory is not None
    self.assertEqual(1, advisory.target_bars)
    self.assertIsNone(self.policy.decide(make_sample(vehicle_speed_mps=8.0, follow_distance_bars=1)))
    advisory = self.policy.decide(make_sample(vehicle_speed_mps=7.9, follow_distance_bars=1))
    assert advisory is not None
    self.assertEqual(AutoFollowAction.DECREASE, advisory.action)
    self.assertEqual(0, advisory.target_bars)

  def test_zero_band_lock_does_not_block_later_transition(self):
    advisory = self.policy.decide(make_sample(vehicle_speed_mps=5.0, follow_distance_bars=1))
    assert advisory is not None
    self.assertEqual(0, advisory.target_bars)
    advisory = self.policy.decide(make_sample(vehicle_speed_mps=11.0, follow_distance_bars=0))
    assert advisory is not None
    self.assertEqual(AutoFollowAction.INCREASE, advisory.action)
    self.assertEqual(1, advisory.target_bars)

  def test_disabled_auto_follow_is_absent(self):
    self.assertIsNone(self.policy.decide(make_sample(auto_follow_enabled=False)))

  def test_invalid_observed_bar_index_is_absent(self):
    for bars in (-1, 4, 1.0, True, "1"):
      with self.subTest(bars=bars):
        self.assertIsNone(self.policy.decide(make_sample(follow_distance_bars=bars)))

  def test_reset_clears_band_lock(self):
    self.assertIsNotNone(self.policy.decide(make_sample(vehicle_speed_mps=11.0, follow_distance_bars=0)))
    self.policy.reset()
    advisory = self.policy.decide(make_sample(vehicle_speed_mps=9.0, follow_distance_bars=1))
    assert advisory is not None
    self.assertEqual(AutoFollowAction.DECREASE, advisory.action)
    self.assertEqual(0, advisory.target_bars)


class EngagementGuardConfigTest(unittest.TestCase):
  def test_rejects_invalid_freshness_limits(self):
    for field in ("max_policy_input_age_s", "max_engagement_observation_age_s"):
      for value in (-1.0, math.nan, math.inf):
        with self.subTest(field=field, value=value), self.assertRaises(ValueError):
          values = {"max_policy_input_age_s": 1.0, "max_engagement_observation_age_s": 1.0}
          EngagementGuardConfig(**replace_dict(values, field, value))


class ManualAccEngagementGuardTest(unittest.TestCase):
  def setUp(self):
    self.config = EngagementGuardConfig(max_policy_input_age_s=1.0, max_engagement_observation_age_s=1.0)
    self.guard = ManualAccEngagementGuard(self.config)

  def arm(self):
    self.assertEqual(ReplayEligibility.ELIGIBLE, self.guard.update(make_sample(manual_engagement_observed=True)))

  def test_ready_or_engaged_without_manual_observation_is_inactive(self):
    samples = (
      make_sample(factory_acc_ready=False, acc_engaged=False),
      make_sample(factory_acc_ready=True, acc_engaged=False),
      make_sample(factory_acc_ready=True, acc_engaged=False, manual_engagement_observed=True),
      make_sample(factory_acc_ready=True, acc_engaged=True),
    )
    for sample in samples:
      with self.subTest(sample=sample):
        self.assertEqual(ReplayEligibility.INACTIVE, self.guard.update(sample))

  def test_manual_engagement_arms_and_active_engagement_remains_armed(self):
    self.arm()
    self.assertEqual(ReplayEligibility.ELIGIBLE, self.guard.update(make_sample()))

  def test_policy_problems_pause_and_recover_without_new_manual_action(self):
    self.arm()
    samples = (
      make_sample(policy_observed_at_s=8.0),
      make_sample(manual_override=True),
      make_sample(driver_stop=True),
      make_sample(driver_monitor_ok=False),
      make_sample(faulted=True),
    )
    for sample in samples:
      with self.subTest(sample=sample):
        self.assertEqual(ReplayEligibility.PAUSED, self.guard.update(sample))
        self.assertEqual(ReplayEligibility.ELIGIBLE, self.guard.update(make_sample()))

  def test_nonfinite_and_negative_policy_inputs_pause_without_disarming(self):
    self.arm()
    for field in ("driver_set_speed_mps", "planner_speed_mps", "current_set_speed_mps", "vehicle_speed_mps"):
      for value in (math.nan, math.inf, -math.inf, -1.0):
        with self.subTest(field=field, value=value):
          self.assertEqual(ReplayEligibility.PAUSED, self.guard.update(make_sample(**{field: value})))
          self.assertEqual(ReplayEligibility.ELIGIBLE, self.guard.update(make_sample()))

  def test_invalid_policy_observation_time_pauses_without_disarming(self):
    self.arm()
    for observed_at_s in (math.nan, math.inf, -1.0, 11.0):
      with self.subTest(observed_at_s=observed_at_s):
        self.assertEqual(ReplayEligibility.PAUSED, self.guard.update(make_sample(policy_observed_at_s=observed_at_s)))
        self.assertEqual(ReplayEligibility.ELIGIBLE, self.guard.update(make_sample()))

  def test_stale_engagement_observation_requires_new_manual_engagement(self):
    self.arm()
    stale = make_sample(engagement_observed_at_s=8.0)
    self.assertEqual(ReplayEligibility.INACTIVE, self.guard.update(stale))
    self.assertEqual(ReplayEligibility.INACTIVE, self.guard.update(make_sample()))
    self.assertEqual(ReplayEligibility.ELIGIBLE, self.guard.update(make_sample(manual_engagement_observed=True)))

  def test_invalid_engagement_observation_time_revokes_opt_in(self):
    invalid_times = (
      {"engagement_observed_at_s": math.nan},
      {"engagement_observed_at_s": math.inf},
      {"engagement_observed_at_s": -1.0},
      {"engagement_observed_at_s": 11.0},
      {"replayed_at_s": math.nan},
      {"replayed_at_s": math.inf},
      {"replayed_at_s": -1.0},
    )
    for overrides in invalid_times:
      with self.subTest(overrides=overrides):
        guard = ManualAccEngagementGuard(self.config)
        self.assertEqual(ReplayEligibility.ELIGIBLE, guard.update(make_sample(manual_engagement_observed=True)))
        self.assertEqual(ReplayEligibility.INACTIVE, guard.update(make_sample(**overrides)))
        self.assertEqual(ReplayEligibility.INACTIVE, guard.update(make_sample()))

  def test_disengagement_and_reconnect_require_new_manual_engagement(self):
    cases = (
      {"driver_cancelled": True},
      {"brake_pressed": True},
      {"critical_dm_disengagement_observed": True},
      {"critical_fault_disengagement_observed": True},
      {"reconnected": True},
      {"acc_engaged": False},
      {"factory_acc_ready": False},
    )
    for overrides in cases:
      with self.subTest(overrides=overrides):
        guard = ManualAccEngagementGuard(self.config)
        self.assertEqual(ReplayEligibility.ELIGIBLE, guard.update(make_sample(manual_engagement_observed=True)))
        interrupted = make_sample(**overrides, manual_engagement_observed=True)
        self.assertEqual(ReplayEligibility.INACTIVE, guard.update(interrupted))
        self.assertEqual(ReplayEligibility.INACTIVE, guard.update(make_sample()))
        self.assertEqual(ReplayEligibility.ELIGIBLE, guard.update(make_sample(manual_engagement_observed=True)))

  def test_manual_engagement_during_policy_pause_is_not_lost(self):
    paused = make_sample(manual_engagement_observed=True, driver_monitor_ok=False)
    self.assertEqual(ReplayEligibility.PAUSED, self.guard.update(paused))
    self.assertEqual(ReplayEligibility.ELIGIBLE, self.guard.update(make_sample()))

  def test_policy_problem_does_not_arm_without_manual_engagement(self):
    self.assertEqual(ReplayEligibility.INACTIVE, self.guard.update(make_sample(driver_monitor_ok=False)))
    self.assertEqual(ReplayEligibility.INACTIVE, self.guard.update(make_sample()))

  def test_reset_revokes_opt_in(self):
    self.arm()
    self.guard.reset()
    self.assertEqual(ReplayEligibility.INACTIVE, self.guard.update(make_sample()))


class ReplayDecisionModelTest(unittest.TestCase):
  def setUp(self):
    self.model = ReplayDecisionModel(
      SetSpeedConfig(speed_step_mps=1.0, minimum_set_speed_mps=20.0, decrease_hysteresis_mps=2.0),
      AutoFollowConfig(speed_bands_mps=(10.0, 20.0, 30.0), lock_release_distance_mps=2.0),
      EngagementGuardConfig(max_policy_input_age_s=1.0, max_engagement_observation_age_s=1.0),
    )

  def assert_no_decisions(self, sample):
    advisories = self.model.decide(sample)
    self.assertIsNone(advisories.set_speed)
    self.assertIsNone(advisories.auto_follow)

  def assert_both_decisions(self, sample):
    advisories = self.model.decide(sample)
    assert advisories.set_speed is not None
    assert advisories.auto_follow is not None
    self.assertEqual(SetSpeedAction.INCREASE, advisories.set_speed.action)
    self.assertEqual(AutoFollowAction.INCREASE, advisories.auto_follow.action)

  def test_ready_only_and_inactive_have_no_decisions(self):
    for overrides in (
      {"factory_acc_ready": False, "acc_engaged": False},
      {"factory_acc_ready": True, "acc_engaged": False},
      {"factory_acc_ready": True, "acc_engaged": True, "manual_engagement_observed": False},
    ):
      with self.subTest(overrides=overrides):
        self.assert_no_decisions(make_decision_sample(**overrides))

  def test_manual_engagement_enables_both_policies(self):
    self.assert_both_decisions(make_decision_sample())

  def test_verified_engagement_continues_without_repeated_manual_action(self):
    self.assert_both_decisions(make_decision_sample())
    self.assert_both_decisions(make_decision_sample(manual_engagement_observed=False))

  def test_policy_pause_suppresses_both_then_automatically_recovers(self):
    self.assert_both_decisions(make_decision_sample())
    paused = make_decision_sample(manual_engagement_observed=False, policy_observed_at_s=8.0)
    self.assert_no_decisions(paused)
    self.assert_both_decisions(make_decision_sample(manual_engagement_observed=False))

  def test_dm_and_fault_pause_both_without_new_manual_action(self):
    for overrides in ({"driver_monitor_ok": False}, {"faulted": True}):
      with self.subTest(overrides=overrides):
        model = ReplayDecisionModel(
          SetSpeedConfig(speed_step_mps=1.0, minimum_set_speed_mps=20.0, decrease_hysteresis_mps=2.0),
          AutoFollowConfig(speed_bands_mps=(10.0, 20.0, 30.0), lock_release_distance_mps=2.0),
          EngagementGuardConfig(max_policy_input_age_s=1.0, max_engagement_observation_age_s=1.0),
        )
        advisories = model.decide(make_decision_sample())
        self.assertIsNotNone(advisories.set_speed)
        self.assertIsNotNone(advisories.auto_follow)
        advisories = model.decide(make_decision_sample(manual_engagement_observed=False, **overrides))
        self.assertIsNone(advisories.set_speed)
        self.assertIsNone(advisories.auto_follow)
        advisories = model.decide(make_decision_sample(manual_engagement_observed=False))
        self.assertIsNotNone(advisories.set_speed)
        self.assertIsNotNone(advisories.auto_follow)

  def test_interruptions_suppress_both_until_new_manual_engagement(self):
    for overrides in (
      {"driver_cancelled": True},
      {"brake_pressed": True},
      {"critical_dm_disengagement_observed": True},
      {"critical_fault_disengagement_observed": True},
      {"reconnected": True},
      {"engagement_observed_at_s": 8.0},
    ):
      with self.subTest(overrides=overrides):
        self.setUp()
        self.assert_both_decisions(make_decision_sample())
        self.assert_no_decisions(make_decision_sample(**overrides))
        self.assert_no_decisions(make_decision_sample(manual_engagement_observed=False))
        self.assert_both_decisions(make_decision_sample())

  def test_policy_pause_preserves_auto_follow_lock(self):
    advisories = self.model.decide(make_decision_sample(vehicle_speed_mps=11.0))
    assert advisories.auto_follow is not None
    self.assertEqual(1, advisories.auto_follow.target_bars)
    paused = make_decision_sample(vehicle_speed_mps=7.0, follow_distance_bars=1, manual_engagement_observed=False, policy_observed_at_s=8.0)
    self.assert_no_decisions(paused)
    resumed = make_decision_sample(vehicle_speed_mps=9.0, follow_distance_bars=1, manual_engagement_observed=False)
    self.assertIsNone(self.model.decide(resumed).auto_follow)

  def test_disengagement_clears_auto_follow_lock(self):
    advisories = self.model.decide(make_decision_sample(vehicle_speed_mps=11.0))
    assert advisories.auto_follow is not None
    self.assertEqual(1, advisories.auto_follow.target_bars)
    cancelled = make_decision_sample(vehicle_speed_mps=7.0, follow_distance_bars=1, manual_engagement_observed=False, brake_pressed=True)
    self.assert_no_decisions(cancelled)
    resumed = make_decision_sample(vehicle_speed_mps=9.0, follow_distance_bars=1)
    advisories = self.model.decide(resumed)
    assert advisories.auto_follow is not None
    self.assertEqual(AutoFollowAction.DECREASE, advisories.auto_follow.action)
    self.assertEqual(0, advisories.auto_follow.target_bars)


if __name__ == "__main__":
  unittest.main()
