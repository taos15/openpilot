import math
import unittest
from typing import Any, cast

from openpilot.pachypilot.replay.lateral_reference import (
  LateralComparisonConfig,
  LateralSample,
  compare_lateral_traces,
  lateral_trace_from_records,
)


def make_records(controller="pid"):
  currents = (0.0, 0.0, 2.0, -2.0) if controller == "pid" else (0.0, 1.0, 1.0, -1.0)
  torques = (0.1, -0.2, 0.3, -0.4) if controller == "pid" else (0.05, -0.1, 0.15, -0.2)
  saturated = (False, True, True, False) if controller == "pid" else (False, False, True, False)
  overrides = (False, False, False, True) if controller == "pid" else (False, False, False, False)
  return [
    {
      "time_s": time_s,
      "target": target,
      "current": current,
      "observed_torque": observed_torque,
      "saturated": is_saturated,
      "override": override,
    }
    for time_s, target, current, observed_torque, is_saturated, override in zip(
      (0.0, 0.5, 1.0, 1.5), (0.0, 1.0, 1.0, -1.0), currents, torques, saturated, overrides, strict=True
    )
  ]


def make_trace(controller="pid", **overrides):
  values = {
    "name": controller,
    "lateral_unit": "deg",
    "torque_unit": "normalized",
    "observed_at_s": 10.0,
    "records": make_records(controller),
  }
  values.update(overrides)
  return lateral_trace_from_records(**values)


def make_config(**overrides):
  values = {"max_observation_age_s": 0.25, "max_sample_interval_s": 0.5}
  values.update(overrides)
  return LateralComparisonConfig(**values)


class LateralFixtureTest(unittest.TestCase):
  def test_simple_records_create_reusable_synthetic_fixture(self):
    records = make_records()
    original = [dict(record) for record in records]
    trace = lateral_trace_from_records("synthetic PID", "deg", "normalized", 10.0, records)
    self.assertEqual(4, len(trace.samples))
    self.assertIsInstance(trace.samples, tuple)
    self.assertEqual(original, records)
    self.assertEqual(trace, lateral_trace_from_records("synthetic PID", "deg", "normalized", 10.0, records))

  def test_missing_or_unknown_record_fields_are_rejected(self):
    for record in ({key: value for key, value in make_records()[0].items() if key != "override"}, {"unexpected": 1}):
      with self.subTest(record=record), self.assertRaises(ValueError):
        lateral_trace_from_records("bad", "deg", "normalized", 10.0, [record])

  def test_nonmapping_and_noniterable_fixtures_are_rejected(self):
    for records in ([1], None):
      with self.subTest(records=records), self.assertRaises(ValueError):
        lateral_trace_from_records("bad", "deg", "normalized", 10.0, cast(Any, records))


class LateralValidationTest(unittest.TestCase):
  def test_sample_rejects_nonfinite_nonnumeric_and_negative_values(self):
    valid = make_records()[0]
    for field in ("time_s", "target", "current", "observed_torque"):
      for value in (math.nan, math.inf, -math.inf, "1", True):
        with self.subTest(field=field, value=value), self.assertRaises(ValueError):
          LateralSample(**valid | {field: value})
    with self.assertRaises(ValueError):
      LateralSample(**valid | {"time_s": -0.1})

  def test_flags_must_be_observed_booleans(self):
    valid = make_records()[0]
    for field in ("saturated", "override"):
      for value in (0, 1, None, "false"):
        with self.subTest(field=field, value=value), self.assertRaises(ValueError):
          LateralSample(**valid | {field: value})

  def test_trace_rejects_short_unordered_and_future_sequences(self):
    records = make_records()
    cases = (
      records[:1],
      records[:1] + records[:1],
      [records[1], records[0]],
      records + [records[-1] | {"time_s": 11.0}],
    )
    for sequence in cases:
      with self.subTest(sequence=sequence), self.assertRaises(ValueError):
        make_trace(records=sequence)

  def test_trace_rejects_invalid_metadata_and_sample_types(self):
    cases = (
      {"name": ""},
      {"lateral_unit": ""},
      {"torque_unit": None},
      {"observed_at_s": math.nan},
      {"observed_at_s": -1.0},
      {"records": [make_records()[0], object()]},
      {"records": None},
    )
    for overrides in cases:
      with self.subTest(overrides=overrides), self.assertRaises(ValueError):
        make_trace(**overrides)

  def test_config_rejects_invalid_limits(self):
    for field in ("max_observation_age_s", "max_sample_interval_s"):
      for value in (math.nan, math.inf, -1.0, True):
        with self.subTest(field=field, value=value), self.assertRaises(ValueError):
          make_config(**{field: value})
    for value in (0.0, -0.1):
      with self.subTest(value=value), self.assertRaises(ValueError):
        make_config(max_sample_interval_s=value)

  def test_comparison_rejects_misaligned_times_and_units(self):
    cases = (
      {"lateral_unit": "rad"},
      {"torque_unit": "Nm"},
      {"records": [record | {"time_s": record["time_s"] + 0.01} for record in make_records("torque")]},
    )
    for overrides in cases:
      with self.subTest(overrides=overrides), self.assertRaises(ValueError):
        compare_lateral_traces(make_trace(), make_trace("torque", **overrides), make_config(), 10.0)

  def test_comparison_rejects_stale_future_and_gapped_sequences(self):
    cases = (
      (make_trace(observed_at_s=9.0), make_trace("torque"), make_config(), 10.0),
      (make_trace(observed_at_s=10.1), make_trace("torque"), make_config(), 10.0),
      (make_trace(), make_trace("torque"), make_config(max_sample_interval_s=0.49), 10.0),
    )
    for pid, torque, config, replayed_at_s in cases:
      with self.subTest(pid=pid, config=config), self.assertRaises(ValueError):
        compare_lateral_traces(pid, torque, config, replayed_at_s)

  def test_comparison_rejects_invalid_replay_inputs(self):
    for replayed_at_s in (-1.0, math.nan, math.inf):
      with self.subTest(replayed_at_s=replayed_at_s), self.assertRaises(ValueError):
        compare_lateral_traces(make_trace(), make_trace("torque"), make_config(), replayed_at_s)
    with self.assertRaises(ValueError):
      compare_lateral_traces(make_records(), make_trace("torque"), make_config(), 10.0)
    with self.assertRaises(ValueError):
      compare_lateral_traces(make_trace(), make_trace("torque"), cast(LateralComparisonConfig, object()), 10.0)


class LateralComparisonTest(unittest.TestCase):
  def setUp(self):
    self.comparison = compare_lateral_traces(make_trace(), make_trace("torque"), make_config(), 10.25)

  def test_tracking_error_metrics_have_explicit_units(self):
    pid = self.comparison.pid
    self.assertEqual("deg", self.comparison.lateral_unit)
    self.assertEqual("normalized", self.comparison.torque_unit)
    self.assertEqual(4, pid.sample_count)
    self.assertEqual(1.5, pid.duration_s)
    self.assertAlmostEqual(0.75, pid.mean_absolute_error_lateral_units)
    self.assertAlmostEqual(math.sqrt(0.75), pid.rms_error_lateral_units)
    self.assertEqual(1.0, pid.peak_absolute_error_lateral_units)
    self.assertEqual(0.0, self.comparison.torque.mean_absolute_error_lateral_units)
    self.assertAlmostEqual(-0.75, self.comparison.mean_absolute_error_delta_lateral_units)
    self.assertAlmostEqual(-math.sqrt(0.75), self.comparison.rms_error_delta_lateral_units)

  def test_error_rate_uses_first_differences_and_actual_intervals(self):
    self.assertAlmostEqual(10.0 / 3.0, self.comparison.pid.mean_absolute_error_rate_lateral_units_per_s)
    self.assertEqual(4.0, self.comparison.pid.peak_absolute_error_rate_lateral_units_per_s)
    self.assertEqual(0.0, self.comparison.torque.mean_absolute_error_rate_lateral_units_per_s)
    self.assertAlmostEqual(-10.0 / 3.0, self.comparison.mean_absolute_error_rate_delta_lateral_units_per_s)
    self.assertEqual(-4.0, self.comparison.peak_absolute_error_rate_delta_lateral_units_per_s)

  def test_peaks_use_observed_target_current_and_torque(self):
    self.assertEqual(1.0, self.comparison.pid.peak_absolute_target_lateral_units)
    self.assertEqual(2.0, self.comparison.pid.peak_absolute_current_lateral_units)
    self.assertEqual(0.4, self.comparison.pid.peak_absolute_observed_torque_torque_units)
    self.assertEqual(0.2, self.comparison.torque.peak_absolute_observed_torque_torque_units)

  def test_saturation_and_override_metrics_use_only_observed_flags(self):
    self.assertEqual(2, self.comparison.pid.saturated_sample_count)
    self.assertEqual(0.5, self.comparison.pid.saturation_sample_fraction)
    self.assertEqual(1, self.comparison.pid.override_sample_count)
    self.assertEqual(0.25, self.comparison.pid.override_sample_fraction)
    self.assertEqual(1, self.comparison.torque.saturated_sample_count)
    self.assertEqual(0, self.comparison.torque.override_sample_count)
    self.assertEqual(-0.25, self.comparison.saturation_sample_fraction_delta)
    self.assertEqual(-0.25, self.comparison.override_sample_fraction_delta)

  def test_override_samples_remain_in_tracking_metrics(self):
    records = make_records()
    records[-1]["override"] = False
    without_flag = compare_lateral_traces(make_trace(records=records), make_trace("torque"), make_config(), 10.0)
    self.assertEqual(
      self.comparison.pid.mean_absolute_error_lateral_units,
      without_flag.pid.mean_absolute_error_lateral_units,
    )

  def test_comparison_is_repeatable_and_does_not_mutate_inputs(self):
    pid = make_trace()
    torque = make_trace("torque")
    first = compare_lateral_traces(pid, torque, make_config(), 10.0)
    second = compare_lateral_traces(pid, torque, make_config(), 10.0)
    self.assertEqual(first, second)
    self.assertEqual(make_trace(), pid)
    self.assertEqual(make_trace("torque"), torque)


if __name__ == "__main__":
  unittest.main()
