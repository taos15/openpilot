"""Synthetic unit tests only; no recorded-drive or vehicle validation is implied."""

import math
import unittest
from dataclasses import replace
from typing import Any

from openpilot.pachypilot.cruise.policy import (
  APRIL_MAX_FUTURE_DECEL_MPS,
  JANUARY_AUTO_FOLLOW_BRAKE_HOLD_SPEED_MPS,
  JANUARY_MAX_FUTURE_DECEL_MPS,
  MPH_TO_MPS,
  AutoFollowTargetPolicy,
  CruisePolicy,
  CruisePolicyConfig,
  CruisePolicySample,
  TargetEligibility,
)
from openpilot.pachypilot.replay.policy import AutoFollowConfig, EngagementGuardConfig, ReplayEligibility, ReplaySample
from openpilot.pachypilot.replay.reference import JveEcoConfig, JveFutureConfig, JveHybridConfig, JveHybridSample, jve_hybrid_reference


def make_replay(**overrides) -> ReplaySample:
  values = {
    "driver_set_speed_mps": 40.0,
    "planner_speed_mps": 30.0,
    "current_set_speed_mps": 20.0,
    "vehicle_speed_mps": 25.0,
    "policy_observed_at_s": 10.0,
    "engagement_observed_at_s": 10.0,
    "replayed_at_s": 10.5,
    "factory_acc_ready": True,
    "acc_engaged": True,
    "manual_engagement_observed": True,
    "auto_follow_enabled": True,
    "follow_distance_bars": 0,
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


def make_config(*, max_future_decel_mps=JANUARY_MAX_FUTURE_DECEL_MPS, eco=None) -> CruisePolicyConfig:
  return CruisePolicyConfig(
    hybrid=JveHybridConfig(
      future=JveFutureConfig(
        acceleration_extension_horizon_s=4.0,
        max_future_accel_mps=10 * MPH_TO_MPS,
        max_future_decel_mps=max_future_decel_mps,
        planner_speed_bias_mps=0.5 / 3.6,
        coast_decel_mps=3 * MPH_TO_MPS,
      ),
      decrease_hysteresis_mps=0.75 * MPH_TO_MPS,
      display_round_to_unit=1.0,
      display_unit_mps=1.0,
      minimum_set_speed_mps=5.0,
      eco=eco,
    ),
    auto_follow=AutoFollowConfig(speed_bands_mps=(10.0, 20.0, 30.0), lock_release_distance_mps=2.0),
    engagement=EngagementGuardConfig(max_policy_input_age_s=1.0, max_engagement_observation_age_s=1.0),
  )


def make_sample(**overrides) -> CruisePolicySample:
  values: dict[str, Any] = {
    "replay": make_replay(),
    "planner_speeds_mps": (30.0, 30.0),
    "planner_accels_mps2": (0.0, 0.0),
    "allow_throttle": True,
  }
  values.update(overrides)
  return CruisePolicySample(**values)


class CruisePolicyConfigTest(unittest.TestCase):
  def test_source_revision_constants_are_distinct(self):
    self.assertEqual(3 * MPH_TO_MPS, JANUARY_MAX_FUTURE_DECEL_MPS)
    self.assertEqual(6 * MPH_TO_MPS, APRIL_MAX_FUTURE_DECEL_MPS)
    self.assertEqual(3 * MPH_TO_MPS, JANUARY_AUTO_FOLLOW_BRAKE_HOLD_SPEED_MPS)

  def test_invalid_brake_hold_speed_is_rejected(self):
    for value in (-1.0, math.nan, math.inf):
      with self.subTest(value=value), self.assertRaises(ValueError):
        replace(make_config(), auto_follow_brake_hold_speed_mps=value)


class CruiseEligibilityTest(unittest.TestCase):
  def setUp(self):
    self.policy = CruisePolicy(make_config())

  def test_manual_engagement_is_required(self):
    decision = self.policy.decide(make_sample(replay=make_replay(manual_engagement_observed=False)))
    self.assertEqual(ReplayEligibility.INACTIVE, decision.eligibility)
    self.assertEqual(TargetEligibility.INACTIVE, decision.set_speed.eligibility)
    self.assertEqual(TargetEligibility.INACTIVE, decision.auto_follow.eligibility)
    self.assertIsNone(decision.set_speed.target)
    self.assertIsNone(decision.auto_follow.target)

  def test_eligible_outputs_only_physical_targets(self):
    decision = self.policy.decide(make_sample())
    self.assertEqual(ReplayEligibility.ELIGIBLE, decision.eligibility)
    self.assertEqual(TargetEligibility.ELIGIBLE, decision.set_speed.eligibility)
    assert decision.set_speed.target is not None
    self.assertEqual(30.0, decision.set_speed.target.target_mps)
    self.assertEqual(40.0, decision.set_speed.target.driver_cap_mps)
    self.assertEqual(TargetEligibility.ELIGIBLE, decision.auto_follow.eligibility)
    assert decision.auto_follow.target is not None
    self.assertEqual(2, decision.auto_follow.target.target_bars)

  def test_common_manual_override_pauses_both_without_disarming(self):
    overridden = make_sample(replay=make_replay(manual_override=True))
    decision = self.policy.decide(overridden)
    self.assertEqual(ReplayEligibility.PAUSED, decision.eligibility)
    self.assertEqual(TargetEligibility.PAUSED, decision.set_speed.eligibility)
    self.assertEqual(TargetEligibility.PAUSED, decision.auto_follow.eligibility)
    self.assertEqual(ReplayEligibility.ELIGIBLE, self.policy.decide(make_sample(replay=make_replay(manual_engagement_observed=False))).eligibility)

  def test_gas_override_pauses_only_set_speed(self):
    decision = self.policy.decide(make_sample(gas_override=True))
    self.assertEqual(TargetEligibility.DRIVER_OVERRIDE, decision.set_speed.eligibility)
    self.assertIsNone(decision.set_speed.target)
    self.assertEqual(TargetEligibility.ELIGIBLE, decision.auto_follow.eligibility)
    assert decision.auto_follow.target is not None
    self.assertEqual(2, decision.auto_follow.target.target_bars)

  def test_set_speed_override_does_not_pause_auto_follow(self):
    decision = self.policy.decide(make_sample(set_speed_override=True))
    self.assertEqual(TargetEligibility.DRIVER_OVERRIDE, decision.set_speed.eligibility)
    self.assertEqual(TargetEligibility.ELIGIBLE, decision.auto_follow.eligibility)

  def test_follow_override_does_not_pause_set_speed(self):
    decision = self.policy.decide(make_sample(follow_override=True))
    self.assertEqual(TargetEligibility.ELIGIBLE, decision.set_speed.eligibility)
    self.assertEqual(TargetEligibility.DRIVER_OVERRIDE, decision.auto_follow.eligibility)
    self.assertIsNone(decision.auto_follow.target)

  def test_disabled_auto_follow_does_not_disable_set_speed(self):
    decision = self.policy.decide(make_sample(replay=make_replay(auto_follow_enabled=False)))
    self.assertEqual(TargetEligibility.ELIGIBLE, decision.set_speed.eligibility)
    self.assertEqual(TargetEligibility.DISABLED, decision.auto_follow.eligibility)

  def test_brake_or_cancel_requires_new_manual_engagement(self):
    for field in ("brake_pressed", "driver_cancelled"):
      with self.subTest(field=field):
        policy = CruisePolicy(make_config())
        self.assertEqual(ReplayEligibility.ELIGIBLE, policy.decide(make_sample()).eligibility)
        interrupted = make_sample(replay=make_replay(manual_engagement_observed=False, **{field: True}))
        self.assertEqual(ReplayEligibility.INACTIVE, policy.decide(interrupted).eligibility)
        still_active = make_sample(replay=make_replay(manual_engagement_observed=False))
        self.assertEqual(ReplayEligibility.INACTIVE, policy.decide(still_active).eligibility)
        self.assertEqual(ReplayEligibility.ELIGIBLE, policy.decide(make_sample()).eligibility)

  def test_integrated_low_speed_brake_still_suppresses_all_targets(self):
    sample = make_sample(replay=make_replay(vehicle_speed_mps=0.0, follow_distance_bars=3, brake_pressed=True))
    decision = self.policy.decide(sample)
    self.assertEqual(ReplayEligibility.INACTIVE, decision.eligibility)
    self.assertEqual(TargetEligibility.INACTIVE, decision.set_speed.eligibility)
    self.assertEqual(TargetEligibility.INACTIVE, decision.auto_follow.eligibility)
    self.assertIsNone(decision.set_speed.target)
    self.assertIsNone(decision.auto_follow.target)

  def test_stale_policy_input_pauses_then_recovers(self):
    stale = make_sample(replay=make_replay(policy_observed_at_s=8.0))
    self.assertEqual(ReplayEligibility.PAUSED, self.policy.decide(stale).eligibility)
    recovered = make_sample(replay=make_replay(manual_engagement_observed=False))
    self.assertEqual(ReplayEligibility.ELIGIBLE, self.policy.decide(recovered).eligibility)


class SetSpeedTargetTest(unittest.TestCase):
  def test_matches_pure_hybrid_reference_before_additional_caps(self):
    sample = make_sample()
    decision = CruisePolicy(make_config()).decide(sample)
    reference = jve_hybrid_reference(
      JveHybridSample(sample.planner_speeds_mps, sample.planner_accels_mps2, True, 25.0, 40.0, 20.0, 0.0),
      make_config().hybrid,
    )
    assert decision.set_speed.target is not None
    self.assertEqual(reference.target_mps, decision.set_speed.target.target_mps)

  def test_driver_cap_is_applied_after_planner_and_eco(self):
    sample = make_sample(replay=make_replay(driver_set_speed_mps=25.9), planner_speeds_mps=(40.0,))
    target = CruisePolicy(make_config()).decide(sample).set_speed.target
    assert target is not None
    self.assertEqual(25.0, target.target_mps)
    self.assertEqual(25.0, target.driver_cap_mps)

  def test_driver_cap_below_factory_minimum_is_explicitly_unachievable(self):
    sample = make_sample(replay=make_replay(driver_set_speed_mps=4.0))
    decision = CruisePolicy(make_config()).decide(sample)
    self.assertEqual(ReplayEligibility.ELIGIBLE, decision.eligibility)
    self.assertEqual(TargetEligibility.UNACHIEVABLE, decision.set_speed.eligibility)
    self.assertIsNone(decision.set_speed.target)
    self.assertEqual(TargetEligibility.ELIGIBLE, decision.auto_follow.eligibility)
    self.assertIsNotNone(decision.auto_follow.target)

  def test_curve_cap_below_factory_minimum_is_explicitly_unachievable(self):
    decision = CruisePolicy(make_config()).decide(make_sample(selected_curve_speed_limit_mps=4.0))
    self.assertEqual(TargetEligibility.UNACHIEVABLE, decision.set_speed.eligibility)
    self.assertIsNone(decision.set_speed.target)
    self.assertEqual(TargetEligibility.ELIGIBLE, decision.auto_follow.eligibility)

  def test_cap_exactly_at_factory_minimum_is_achievable(self):
    for sample in (
      make_sample(replay=make_replay(driver_set_speed_mps=5.0)),
      make_sample(selected_curve_speed_limit_mps=5.0),
    ):
      with self.subTest(sample=sample):
        decision = CruisePolicy(make_config()).decide(sample)
        self.assertEqual(TargetEligibility.ELIGIBLE, decision.set_speed.eligibility)
        assert decision.set_speed.target is not None
        self.assertEqual(5.0, decision.set_speed.target.target_mps)

  def test_unachievable_cap_does_not_advance_hysteresis_state(self):
    policy = CruisePolicy(make_config())
    policy.decide(make_sample())
    impossible = make_sample(
      replay=make_replay(manual_engagement_observed=False, driver_set_speed_mps=4.0),
      planner_speeds_mps=(10.0,),
      planner_accels_mps2=(0.0,),
    )
    self.assertEqual(TargetEligibility.UNACHIEVABLE, policy.decide(impossible).set_speed.eligibility)
    resumed = make_sample(
      replay=make_replay(manual_engagement_observed=False),
      planner_speeds_mps=(29.9,),
      planner_accels_mps2=(0.0,),
    )
    target = policy.decide(resumed).set_speed.target
    assert target is not None
    self.assertEqual(30.0, target.target_mps)

  def test_factory_minimum_is_a_physical_lower_bound(self):
    sample = make_sample(planner_speeds_mps=(), planner_accels_mps2=())
    target = CruisePolicy(make_config()).decide(sample).set_speed.target
    assert target is not None
    self.assertEqual(5.0, target.target_mps)

  def test_single_selected_curve_cap_limits_final_target(self):
    sample = make_sample(selected_curve_speed_limit_mps=18.9)
    target = CruisePolicy(make_config()).decide(sample).set_speed.target
    assert target is not None
    self.assertEqual(18.0, target.target_mps)
    self.assertEqual(18.9, target.selected_curve_speed_limit_mps)
    self.assertLessEqual(target.target_mps, target.driver_cap_mps)

  def test_more_restrictive_driver_cap_beats_curve_cap(self):
    sample = make_sample(replay=make_replay(driver_set_speed_mps=16.0), selected_curve_speed_limit_mps=18.0)
    target = CruisePolicy(make_config()).decide(sample).set_speed.target
    assert target is not None
    self.assertEqual(16.0, target.target_mps)

  def test_eco_limits_speed_ahead(self):
    eco = JveEcoConfig(
      speed_ahead_mph=5.0,
      reduction_rate=0.0,
      reduction_start_speed_mps=20 * MPH_TO_MPS,
      minimum_reduced_speed_ahead_mph=2.0,
      mph_to_mps=MPH_TO_MPS,
    )
    sample = make_sample(replay=make_replay(vehicle_speed_mps=10.0), planner_speeds_mps=(40.0,))
    target = CruisePolicy(make_config(eco=eco)).decide(sample).set_speed.target
    assert target is not None
    self.assertEqual(math.floor(10.0 + 5 * MPH_TO_MPS), target.target_mps)

  def test_coasting_uses_january_source_coast_target(self):
    sample = make_sample(allow_throttle=False)
    target = CruisePolicy(make_config()).decide(sample).set_speed.target
    assert target is not None
    self.assertEqual(math.floor(25.0 - 3 * MPH_TO_MPS), target.target_mps)

  def test_april_braking_clip_is_explicit_not_silently_selected(self):
    sample = make_sample(planner_speeds_mps=(30.0,), planner_accels_mps2=(-3.0,))
    january_target = CruisePolicy(make_config()).decide(sample).set_speed.target
    april_target = CruisePolicy(make_config(max_future_decel_mps=APRIL_MAX_FUTURE_DECEL_MPS)).decide(sample).set_speed.target
    assert january_target is not None
    assert april_target is not None
    january = january_target.target_mps
    april = april_target.target_mps
    self.assertEqual(28.0, january)
    self.assertEqual(27.0, april)
    self.assertLess(april, january)

  def test_invalid_hybrid_input_pauses_only_set_speed(self):
    samples = (
      make_sample(planner_speeds_mps=(30.0,), planner_accels_mps2=()),
      make_sample(planner_speeds_mps=(math.nan,)),
      make_sample(planner_speeds_mps=(-1.0,)),
      make_sample(planner_accels_mps2=(math.inf,)),
      make_sample(selected_curve_speed_limit_mps=-1.0),
      make_sample(selected_curve_speed_limit_mps=math.nan),
    )
    for sample in samples:
      with self.subTest(sample=sample):
        decision = CruisePolicy(make_config()).decide(sample)
        self.assertEqual(TargetEligibility.PAUSED, decision.set_speed.eligibility)
        self.assertIsNone(decision.set_speed.target)
        self.assertEqual(TargetEligibility.ELIGIBLE, decision.auto_follow.eligibility)

  def test_decrease_hysteresis_is_preserved_and_reset_on_disengagement(self):
    policy = CruisePolicy(make_config())
    policy.decide(make_sample())
    held = make_sample(replay=make_replay(manual_engagement_observed=False), planner_speeds_mps=(29.9,), planner_accels_mps2=(0.0,))
    held_target = policy.decide(held).set_speed.target
    assert held_target is not None
    self.assertEqual(30.0, held_target.target_mps)
    cancelled = make_sample(replay=make_replay(manual_engagement_observed=False, driver_cancelled=True))
    policy.decide(cancelled)
    after_reset = make_sample(planner_speeds_mps=(29.0,), planner_accels_mps2=(0.0,))
    reset_target = policy.decide(after_reset).set_speed.target
    assert reset_target is not None
    self.assertEqual(29.0, reset_target.target_mps)


class AutoFollowTargetTest(unittest.TestCase):
  def test_exact_crossovers_and_current_band_target(self):
    policy = CruisePolicy(make_config())
    for speed, current, expected in ((9.9, 1, 0), (10.0, 0, 1), (20.0, 1, 2), (30.0, 2, 3), (15.0, 1, 1)):
      with self.subTest(speed=speed, current=current):
        sample = make_sample(replay=make_replay(vehicle_speed_mps=speed, follow_distance_bars=current))
        target = policy.decide(sample).auto_follow.target
        assert target is not None
        self.assertEqual(expected, target.target_bars)

  def test_january_brake_hold_above_three_mph(self):
    policy = AutoFollowTargetPolicy(make_config().auto_follow, JANUARY_AUTO_FOLLOW_BRAKE_HOLD_SPEED_MPS)
    sample = make_replay(vehicle_speed_mps=JANUARY_AUTO_FOLLOW_BRAKE_HOLD_SPEED_MPS + 0.01, follow_distance_bars=3)
    decision = policy.decide(sample, brake_pressed=True)
    self.assertEqual(TargetEligibility.DRIVER_OVERRIDE, decision.eligibility)
    self.assertIsNone(decision.target)

  def test_january_allows_gap_change_at_or_below_three_mph(self):
    for speed in (0.0, JANUARY_AUTO_FOLLOW_BRAKE_HOLD_SPEED_MPS):
      with self.subTest(speed=speed):
        policy = AutoFollowTargetPolicy(make_config().auto_follow, JANUARY_AUTO_FOLLOW_BRAKE_HOLD_SPEED_MPS)
        decision = policy.decide(make_replay(vehicle_speed_mps=speed, follow_distance_bars=3), brake_pressed=True)
        self.assertEqual(TargetEligibility.ELIGIBLE, decision.eligibility)
        assert decision.target is not None
        self.assertEqual(0, decision.target.target_bars)

  def test_lock_is_preserved_during_follow_override(self):
    policy = CruisePolicy(make_config())
    first = make_sample(replay=make_replay(vehicle_speed_mps=11.0, follow_distance_bars=0))
    first_target = policy.decide(first).auto_follow.target
    assert first_target is not None
    self.assertEqual(1, first_target.target_bars)
    overridden = make_sample(replay=make_replay(manual_engagement_observed=False, vehicle_speed_mps=7.0, follow_distance_bars=1), follow_override=True)
    self.assertEqual(TargetEligibility.DRIVER_OVERRIDE, policy.decide(overridden).auto_follow.eligibility)
    resumed = make_sample(replay=make_replay(manual_engagement_observed=False, vehicle_speed_mps=9.0, follow_distance_bars=1))
    resumed_target = policy.decide(resumed).auto_follow.target
    assert resumed_target is not None
    self.assertEqual(1, resumed_target.target_bars)

  def test_disengagement_clears_lock(self):
    policy = CruisePolicy(make_config())
    policy.decide(make_sample(replay=make_replay(vehicle_speed_mps=11.0, follow_distance_bars=0)))
    cancelled = make_sample(replay=make_replay(manual_engagement_observed=False, driver_cancelled=True))
    policy.decide(cancelled)
    resumed = make_sample(replay=make_replay(vehicle_speed_mps=9.0, follow_distance_bars=1))
    target = policy.decide(resumed).auto_follow.target
    assert target is not None
    self.assertEqual(0, target.target_bars)

  def test_invalid_bars_pause_only_auto_follow(self):
    for bars in (-1, 4, 1.0, True):
      with self.subTest(bars=bars):
        sample = make_sample(replay=make_replay(follow_distance_bars=bars))
        decision = CruisePolicy(make_config()).decide(sample)
        self.assertEqual(TargetEligibility.PAUSED, decision.auto_follow.eligibility)
        self.assertEqual(TargetEligibility.ELIGIBLE, decision.set_speed.eligibility)


if __name__ == "__main__":
  unittest.main()
