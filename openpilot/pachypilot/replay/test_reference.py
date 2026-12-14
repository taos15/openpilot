import math
import unittest

from openpilot.pachypilot.replay.policy import SetSpeedAction
from openpilot.pachypilot.replay.reference import (
  CurvePolicyComparison,
  JveCurveConfig,
  JveCurveReference,
  JveCurveSample,
  JveCurveStatus,
  JveEcoConfig,
  JveFutureConfig,
  JveHybridConfig,
  JveHybridSample,
  UpstreamCurveConfig,
  UpstreamCurveSample,
  compare_curve_policies,
  jve_curve_reference,
  jve_hybrid_reference,
  upstream_curve_reference,
)

MPH_TO_MPS = 0.44704
KPH_TO_MPS = 1.0 / 3.6


def make_future_config(max_future_decel_mps=3 * MPH_TO_MPS):
  return JveFutureConfig(
    acceleration_extension_horizon_s=4.0,
    max_future_accel_mps=10 * MPH_TO_MPS,
    max_future_decel_mps=max_future_decel_mps,
    planner_speed_bias_mps=KPH_TO_MPS / 2,
    coast_decel_mps=3 * MPH_TO_MPS,
  )


def make_hybrid_config(max_future_decel_mps=3 * MPH_TO_MPS, eco=None, minimum_set_speed_mps=20 * KPH_TO_MPS):
  return JveHybridConfig(
    future=make_future_config(max_future_decel_mps),
    decrease_hysteresis_mps=0.75 * MPH_TO_MPS,
    display_round_to_unit=3.6,
    display_unit_mps=KPH_TO_MPS,
    minimum_set_speed_mps=minimum_set_speed_mps,
    eco=eco,
  )


def make_hybrid_sample(**overrides):
  values = {
    "planner_speeds_mps": (30.0, 32.0),
    "planner_accels_mps2": (0.0, 0.0),
    "allow_throttle": True,
    "vehicle_speed_mps": 25.0,
    "driver_set_speed_mps": 40.0,
    "current_set_speed_mps": 20.0,
    "previous_target_mps": 0.0,
  }
  values.update(overrides)
  return JveHybridSample(**values)


def make_curve_config(**overrides):
  values = {
    "base_lateral_accel_mps2": 2.975,
    "vehicle_speed_lateral_accel_slope": 0.0375,
    "speed_drop_off": 2.0,
    "speed_ratio": 1.0,
    "minimum_curvature_per_m": 1e-4,
  }
  values.update(overrides)
  return JveCurveConfig(**values)


def make_curve_sample(**overrides):
  values = {
    "enabled": True,
    "experimental_mode": False,
    "vehicle_speed_mps": 20.0,
    "desired_curvature_per_m": 0.01,
  }
  values.update(overrides)
  return JveCurveSample(**values)


def make_upstream_config():
  return UpstreamCurveConfig(
    gravity_mps2=9.81,
    max_lateral_accel_mps2=2.8,
    max_accel_offset_mps2=0.5,
    max_offset_jerk_mps3=0.5,
    lookahead_time_s=6.0,
    dt_s=0.1,
  )


def make_upstream_sample(**overrides):
  values = {
    "times_s": (0.0, 1.0, 7.0),
    "velocities_mps": (20.0, 20.0, 20.0),
    "yaw_rates_rad_s": (0.0, 0.2, 0.2),
    "roll_rad": 0.0,
    "previous_accel_offset_mps2": 0.0,
    "model_accel_mps2": 1.0,
  }
  values.update(overrides)
  return UpstreamCurveSample(**values)


class JveHybridReferenceTest(unittest.TestCase):
  def test_january_and_april_differ_only_in_negative_extension_clip(self):
    sample = make_hybrid_sample(planner_accels_mps2=(-3.0, -3.0))
    january = jve_hybrid_reference(sample, make_hybrid_config(3 * MPH_TO_MPS))
    april = jve_hybrid_reference(sample, make_hybrid_config(6 * MPH_TO_MPS))
    self.assertAlmostEqual(31 + KPH_TO_MPS / 2 - 3 * MPH_TO_MPS, january.future_target_mps)
    self.assertAlmostEqual(31 + KPH_TO_MPS / 2 - 6 * MPH_TO_MPS, april.future_target_mps)
    self.assertAlmostEqual(3 * MPH_TO_MPS, january.future_target_mps - april.future_target_mps)

  def test_january_and_april_positive_extension_is_identical(self):
    sample = make_hybrid_sample(planner_accels_mps2=(5.0, 5.0))
    january = jve_hybrid_reference(sample, make_hybrid_config(3 * MPH_TO_MPS))
    april = jve_hybrid_reference(sample, make_hybrid_config(6 * MPH_TO_MPS))
    expected = 31 + KPH_TO_MPS / 2 + 10 * MPH_TO_MPS
    self.assertAlmostEqual(expected, january.future_target_mps)
    self.assertEqual(january, april)

  def test_empty_planner_trajectory_has_zero_future_target(self):
    sample = make_hybrid_sample(planner_speeds_mps=(), planner_accels_mps2=())
    self.assertEqual(0.0, jve_hybrid_reference(sample, make_hybrid_config()).future_target_mps)

  def test_coasting_overrides_planner_future_target(self):
    sample = make_hybrid_sample(allow_throttle=False)
    reference = jve_hybrid_reference(sample, make_hybrid_config())
    self.assertEqual(25.0 - 3 * MPH_TO_MPS, reference.future_target_mps)

  def test_hysteresis_is_a_pure_explicit_state_transition(self):
    sample = make_hybrid_sample(planner_speeds_mps=(30.0,), previous_target_mps=30.2)
    reference = jve_hybrid_reference(sample, make_hybrid_config())
    self.assertEqual(30.2, reference.filtered_target_mps)
    self.assertEqual(30.2, sample.previous_target_mps)
    self.assertEqual(reference, jve_hybrid_reference(sample, make_hybrid_config()))

  def test_eco_speed_ahead_cap_follows_hysteresis(self):
    eco = JveEcoConfig(
      speed_ahead_mph=10.0,
      reduction_rate=0.25,
      reduction_start_speed_mps=20 * MPH_TO_MPS,
      minimum_reduced_speed_ahead_mph=2.0,
      mph_to_mps=MPH_TO_MPS,
    )
    sample = make_hybrid_sample(planner_speeds_mps=(40.0,), vehicle_speed_mps=30.0, current_set_speed_mps=30.0, previous_target_mps=40.0)
    reference = jve_hybrid_reference(sample, make_hybrid_config(eco=eco))
    reduction = (30.0 - 20 * MPH_TO_MPS) * 0.25
    expected_cap = 30.0 + (10.0 - reduction) * MPH_TO_MPS
    self.assertAlmostEqual(expected_cap, reference.eco_limited_target_mps)
    self.assertEqual(math.floor(expected_cap * 3.6) * KPH_TO_MPS, reference.target_mps)
    self.assertEqual(SetSpeedAction.INCREASE, reference.action)

  def test_eco_reduction_outside_source_window_is_not_applied(self):
    eco = JveEcoConfig(10.0, 1.0, 20 * MPH_TO_MPS, 2.0, MPH_TO_MPS)
    sample = make_hybrid_sample(planner_speeds_mps=(40.0,), vehicle_speed_mps=30.0, previous_target_mps=40.0)
    reference = jve_hybrid_reference(sample, make_hybrid_config(eco=eco))
    self.assertAlmostEqual(30.0 + 10 * MPH_TO_MPS, reference.eco_limited_target_mps)

  def test_eco_reduced_speed_ahead_uses_source_minimum(self):
    eco = JveEcoConfig(3.0, 1.0, 30.0, 2.0, MPH_TO_MPS)
    sample = make_hybrid_sample(planner_speeds_mps=(40.0,), vehicle_speed_mps=32.0, previous_target_mps=40.0)
    reference = jve_hybrid_reference(sample, make_hybrid_config(eco=eco))
    self.assertAlmostEqual(32.0 + 2 * MPH_TO_MPS, reference.eco_limited_target_mps)

  def test_driver_ceiling_is_applied_after_eco(self):
    sample = make_hybrid_sample(driver_set_speed_mps=25.0)
    reference = jve_hybrid_reference(sample, make_hybrid_config())
    self.assertGreater(reference.eco_limited_target_mps, 25.0)
    self.assertEqual(math.floor(25.0 * 3.6) * KPH_TO_MPS, reference.target_mps)

  def test_no_decrease_advisory_at_configured_minimum(self):
    sample = make_hybrid_sample(planner_speeds_mps=(20.0,), current_set_speed_mps=30.0, previous_target_mps=30.0)
    reference = jve_hybrid_reference(sample, make_hybrid_config(minimum_set_speed_mps=30.0))
    self.assertIsNone(reference.action)

  def test_nonempty_speed_trajectory_requires_acceleration_inputs(self):
    with self.assertRaises(ValueError):
      jve_hybrid_reference(make_hybrid_sample(planner_accels_mps2=()), make_hybrid_config())


class JveCurveReferenceTest(unittest.TestCase):
  def test_source_speed_cap(self):
    reference = jve_curve_reference(make_curve_sample(), make_curve_config())
    self.assertEqual(JveCurveStatus.APPLIED, reference.status)
    assert reference.lateral_accel_limit_mps2 is not None
    assert reference.speed_limit_mps is not None
    self.assertAlmostEqual(2.225, reference.lateral_accel_limit_mps2)
    self.assertAlmostEqual(math.sqrt(2.225 / 0.01), reference.speed_limit_mps)

  def test_curvature_sign_and_january_april_behavior_are_identical(self):
    positive = jve_curve_reference(make_curve_sample(), make_curve_config())
    negative = jve_curve_reference(make_curve_sample(desired_curvature_per_m=-0.01), make_curve_config())
    january = jve_curve_reference(make_curve_sample(), make_curve_config())
    april = jve_curve_reference(make_curve_sample(), make_curve_config())
    self.assertEqual(positive, negative)
    self.assertEqual(january, april)

  def test_source_drop_off_and_speed_ratio(self):
    config = make_curve_config(speed_drop_off=3.0, speed_ratio=0.8)
    reference = jve_curve_reference(make_curve_sample(), config)
    dropped_accel = math.sqrt(2.225) ** 3.0
    assert reference.lateral_accel_limit_mps2 is not None
    assert reference.speed_limit_mps is not None
    self.assertAlmostEqual(dropped_accel, reference.lateral_accel_limit_mps2)
    self.assertAlmostEqual(math.sqrt(dropped_accel / 0.01) * 0.8, reference.speed_limit_mps)

  def test_disabled_experimental_and_zero_curvature_are_inactive(self):
    for overrides in ({"enabled": False}, {"experimental_mode": True}, {"desired_curvature_per_m": 0.0}):
      with self.subTest(overrides=overrides):
        reference = jve_curve_reference(make_curve_sample(**overrides), make_curve_config())
        self.assertEqual(JveCurveReference(JveCurveStatus.INACTIVE, None, None), reference)

  def test_negative_lateral_accel_limit_is_explicitly_unsupported(self):
    reference = jve_curve_reference(make_curve_sample(vehicle_speed_mps=100.0), make_curve_config())
    self.assertEqual(JveCurveStatus.UNSUPPORTED_NEGATIVE_LATERAL_ACCEL, reference.status)
    self.assertIsNone(reference.speed_limit_mps)

  def test_source_minimum_curvature_is_used(self):
    reference = jve_curve_reference(make_curve_sample(desired_curvature_per_m=1e-8), make_curve_config())
    assert reference.speed_limit_mps is not None
    self.assertAlmostEqual(math.sqrt(2.225 / 1e-4), reference.speed_limit_mps)


class UpstreamCurveReferenceTest(unittest.TestCase):
  def test_predicted_lateral_accel_applies_jerk_limited_offset_once(self):
    reference = upstream_curve_reference(make_upstream_sample(), make_upstream_config())
    self.assertTrue(reference.threshold_triggered)
    self.assertEqual(-0.5, reference.target_offset_mps2)
    self.assertAlmostEqual(-0.05, reference.accel_offset_mps2)
    self.assertAlmostEqual(0.95, reference.adjusted_model_accel_mps2)

  def test_offset_ramps_back_toward_zero(self):
    sample = make_upstream_sample(yaw_rates_rad_s=(0.0, 0.0, 0.0), previous_accel_offset_mps2=-0.45)
    reference = upstream_curve_reference(sample, make_upstream_config())
    self.assertFalse(reference.threshold_triggered)
    self.assertAlmostEqual(-0.4, reference.accel_offset_mps2)
    self.assertAlmostEqual(0.6, reference.adjusted_model_accel_mps2)

  def test_roll_is_included_in_lateral_acceleration(self):
    sample = make_upstream_sample(yaw_rates_rad_s=(0.0, 0.0, 0.0), roll_rad=1.0)
    self.assertTrue(upstream_curve_reference(sample, make_upstream_config()).threshold_triggered)

  def test_lookahead_boundary_is_strict(self):
    sample = make_upstream_sample(times_s=(6.0,), velocities_mps=(20.0,), yaw_rates_rad_s=(1.0,))
    self.assertFalse(upstream_curve_reference(sample, make_upstream_config()).threshold_triggered)

  def test_below_threshold_has_no_offset(self):
    sample = make_upstream_sample(yaw_rates_rad_s=(0.0, 0.01, 0.01))
    reference = upstream_curve_reference(sample, make_upstream_config())
    self.assertEqual(0.0, reference.accel_offset_mps2)
    self.assertEqual(1.0, reference.adjusted_model_accel_mps2)


class CurvePolicyComparisonTest(unittest.TestCase):
  def compare(self, nominal_speed_mps=30.0, curve_overrides=None, upstream_overrides=None) -> CurvePolicyComparison:
    return compare_curve_policies(
      nominal_speed_mps,
      make_curve_sample(**(curve_overrides or {})),
      make_curve_config(),
      make_upstream_sample(**(upstream_overrides or {})),
      make_upstream_config(),
    )

  def test_detects_simultaneous_jve_speed_cap_and_upstream_offset(self):
    comparison = self.compare()
    self.assertTrue(comparison.jve_speed_limit_active)
    self.assertTrue(comparison.upstream_offset_active)
    self.assertTrue(comparison.double_curvature_application)
    self.assertAlmostEqual(0.95, comparison.upstream.adjusted_model_accel_mps2)

  def test_jve_only_is_not_double_application(self):
    comparison = self.compare(upstream_overrides={"yaw_rates_rad_s": (0.0, 0.0, 0.0)})
    self.assertTrue(comparison.jve_speed_limit_active)
    self.assertFalse(comparison.upstream_offset_active)
    self.assertFalse(comparison.double_curvature_application)

  def test_upstream_only_is_not_double_application(self):
    comparison = self.compare(curve_overrides={"enabled": False})
    self.assertFalse(comparison.jve_speed_limit_active)
    self.assertTrue(comparison.upstream_offset_active)
    self.assertFalse(comparison.double_curvature_application)

  def test_nonlimiting_jve_cap_is_not_double_application(self):
    comparison = self.compare(nominal_speed_mps=1.0)
    self.assertFalse(comparison.jve_speed_limit_active)
    self.assertFalse(comparison.double_curvature_application)

  def test_unsupported_jve_region_makes_overlap_unknown(self):
    comparison = self.compare(curve_overrides={"vehicle_speed_mps": 100.0})
    self.assertIsNone(comparison.jve_speed_limit_active)
    self.assertIsNone(comparison.double_curvature_application)


if __name__ == "__main__":
  unittest.main()
