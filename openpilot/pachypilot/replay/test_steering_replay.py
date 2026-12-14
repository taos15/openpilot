import math
import unittest
from typing import Any, cast

from openpilot.common.realtime import DT_CTRL
from openpilot.pachypilot.replay.lateral_reference import LateralComparisonConfig, compare_lateral_traces
from openpilot.pachypilot.replay.steering_replay import (
  PACIFICA_PLATFORM,
  SteeringReplaySample,
  compare_pacifica_steering,
  steering_samples_from_records,
)


def make_records(count=240):
  return [
    {
      "time_s": index * DT_CTRL,
      "active": True,
      "speed_mps": 20.0 + math.sin(index / 40.0),
      "steering_angle_deg": 2.0 * math.sin(index / 25.0),
      "steering_rate_degps": 10.0 * math.cos(index / 30.0),
      "steering_pressed": index == 170,
      "roll_rad": 0.002 * math.sin(index / 50.0),
      "angle_offset_deg": 0.2,
      "steer_limited_by_safety": False,
      "desired_curvature_per_m": 0.0015 * math.sin(index / 35.0),
      "curvature_limited": 180 <= index < 230,
      "lateral_delay_s": 0.1,
    }
    for index in range(count)
  ]


def make_samples(count=240):
  return steering_samples_from_records(make_records(count))


def make_config(**overrides):
  values = {"max_observation_age_s": 0.0, "max_sample_interval_s": DT_CTRL + 1e-9}
  values.update(overrides)
  return LateralComparisonConfig(**values)


def make_result(samples=None, config=None, observed_at_s=None, replayed_at_s=None):
  if samples is None:
    samples = make_samples()
  samples = tuple(samples)
  if observed_at_s is None:
    observed_at_s = samples[-1].time_s
  if replayed_at_s is None:
    replayed_at_s = observed_at_s
  return compare_pacifica_steering(samples, config or make_config(), observed_at_s, replayed_at_s)


class SteeringReplayInputTest(unittest.TestCase):
  def test_records_create_immutable_samples_without_mutating_records(self):
    records = make_records(3)
    original = [dict(record) for record in records]
    samples = steering_samples_from_records(records)
    self.assertEqual(3, len(samples))
    self.assertIsInstance(samples, tuple)
    self.assertTrue(all(isinstance(sample, SteeringReplaySample) for sample in samples))
    self.assertEqual(original, records)
    self.assertEqual(samples, steering_samples_from_records(records))

  def test_missing_unknown_and_nonmapping_records_are_rejected(self):
    missing = {key: value for key, value in make_records(1)[0].items() if key != "steering_pressed"}
    for records in ([missing], [make_records(1)[0] | {"unexpected": 1}], [object()], None):
      with self.subTest(records=records), self.assertRaises(ValueError):
        steering_samples_from_records(cast(Any, records))

  def test_sample_rejects_nonfinite_nonnumeric_and_out_of_range_values(self):
    valid = make_records(1)[0]
    numeric_fields = (
      "time_s",
      "speed_mps",
      "steering_angle_deg",
      "steering_rate_degps",
      "roll_rad",
      "angle_offset_deg",
      "desired_curvature_per_m",
      "lateral_delay_s",
    )
    for field in numeric_fields:
      for value in (math.nan, math.inf, -math.inf, "1", True):
        with self.subTest(field=field, value=value), self.assertRaises(ValueError):
          SteeringReplaySample(**valid | {field: value})
    for field in ("time_s", "lateral_delay_s"):
      with self.subTest(field=field), self.assertRaises(ValueError):
        SteeringReplaySample(**valid | {field: -0.01})
    for value in (0.0, -1.0):
      with self.subTest(speed=value), self.assertRaises(ValueError):
        SteeringReplaySample(**valid | {"speed_mps": value})

  def test_sample_flags_must_be_booleans(self):
    valid = make_records(1)[0]
    for field in ("active", "steering_pressed", "steer_limited_by_safety", "curvature_limited"):
      for value in (0, 1, None, "false"):
        with self.subTest(field=field, value=value), self.assertRaises(ValueError):
          SteeringReplaySample(**valid | {field: value})


class SteeringReplayValidationTest(unittest.TestCase):
  def test_rejects_short_wrong_type_and_noniterable_sequences(self):
    for samples in (make_samples(1), [make_samples(2)[0], object()], None):
      with self.subTest(samples=samples), self.assertRaises(ValueError):
        compare_pacifica_steering(cast(Any, samples), make_config(), 0.0, 0.0)

  def test_rejects_inactive_samples_instead_of_hiding_missing_targets(self):
    records = make_records(3)
    records[1]["active"] = False
    with self.assertRaisesRegex(ValueError, "active samples"):
      make_result(steering_samples_from_records(records))

  def test_rejects_unordered_duplicate_and_non_control_dt_samples(self):
    records = make_records(3)
    cases = (
      [records[1], records[0]],
      [records[0], records[0]],
      [records[0], records[1] | {"time_s": 0.02}, records[2]],
    )
    for sequence in cases:
      with self.subTest(sequence=sequence), self.assertRaises(ValueError):
        make_result(steering_samples_from_records(sequence))

  def test_reuses_staleness_observation_time_and_sample_gap_limits(self):
    samples = make_samples(3)
    observed_at_s = samples[-1].time_s
    cases = (
      (make_config(), observed_at_s - 0.01, observed_at_s),
      (make_config(), observed_at_s + 0.01, observed_at_s),
      (make_config(), observed_at_s, observed_at_s - 0.01),
      (make_config(max_sample_interval_s=DT_CTRL / 2), observed_at_s, observed_at_s),
    )
    for config, observed, replayed in cases:
      with self.subTest(config=config, observed=observed, replayed=replayed), self.assertRaises(ValueError):
        make_result(samples, config, observed, replayed)


class PacificaSteeringComparisonTest(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.samples = make_samples()
    cls.result = make_result(cls.samples)

  def test_runs_both_real_controllers_on_aligned_pacifica_inputs(self):
    result = self.result
    self.assertEqual(str(PACIFICA_PLATFORM), result.car_fingerprint)
    self.assertEqual(len(self.samples), len(result.pid_trace.samples))
    self.assertEqual(len(self.samples), len(result.torque_trace.samples))
    self.assertEqual("deg", result.metrics.lateral_unit)
    self.assertEqual("normalized", result.metrics.torque_unit)
    self.assertTrue(any(sample.observed_torque != 0 for sample in result.pid_trace.samples))
    self.assertTrue(any(sample.observed_torque != 0 for sample in result.torque_trace.samples))
    self.assertNotEqual(
      tuple(sample.observed_torque for sample in result.pid_trace.samples),
      tuple(sample.observed_torque for sample in result.torque_trace.samples),
    )

  def test_common_observations_and_targets_are_aligned(self):
    for index, (source, pid, torque) in enumerate(zip(self.samples, self.result.pid_trace.samples, self.result.torque_trace.samples, strict=True)):
      with self.subTest(index=index):
        self.assertEqual(source.time_s, pid.time_s)
        self.assertEqual(source.time_s, torque.time_s)
        self.assertEqual(source.steering_angle_deg, pid.current)
        self.assertEqual(source.steering_angle_deg, torque.current)
        self.assertEqual(source.steering_pressed, pid.override)
        self.assertEqual(source.steering_pressed, torque.override)
        self.assertTrue(math.isfinite(pid.target))
        self.assertTrue(math.isfinite(torque.target))

  def test_metrics_are_calculated_by_lateral_reference(self):
    expected = compare_lateral_traces(
      self.result.pid_trace,
      self.result.torque_trace,
      make_config(),
      self.samples[-1].time_s,
    )
    self.assertEqual(expected, self.result.metrics)
    self.assertTrue(math.isfinite(self.result.metrics.mean_absolute_error_delta_lateral_units))
    self.assertTrue(math.isfinite(self.result.metrics.rms_error_delta_lateral_units))

  def test_override_and_saturation_are_observed_without_filtering_samples(self):
    self.assertEqual(1, self.result.metrics.pid.override_sample_count)
    self.assertEqual(1, self.result.metrics.torque.override_sample_count)
    self.assertGreater(self.result.metrics.pid.saturated_sample_count, 0)
    self.assertGreater(self.result.metrics.torque.saturated_sample_count, 0)
    self.assertEqual(len(self.samples), self.result.metrics.pid.sample_count)
    self.assertEqual(len(self.samples), self.result.metrics.torque.sample_count)

  def test_repeat_replay_is_deterministic_and_does_not_mutate_inputs(self):
    original = tuple(self.samples)
    repeated = make_result(self.samples)
    self.assertEqual(self.result, repeated)
    self.assertEqual(original, self.samples)


if __name__ == "__main__":
  unittest.main()
