"""Read-only comparison of recorded or synthetic Pacifica lateral traces.

This module compares observations from PID and torque steering; it does not run
or reconstruct either controller. Target and current values must use the same
caller-declared lateral unit in both traces. Observed torque has its own unit,
and saturation and driver-override flags must come from the recording or
fixture. No steering commands, tuning values, or parity claims are produced.

Times and observation ages are seconds. Error rates are first differences of
``current - target`` divided by their sample interval. Mean error metrics are
sample-weighted; mean error rate is interval-weighted (each interval has equal
weight). All samples, including overridden samples, contribute to tracking
metrics so the flags remain observations rather than hidden filters.
"""

import math
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from itertools import pairwise
from typing import Any, SupportsFloat, SupportsIndex, cast


@dataclass(frozen=True)
class LateralSample:
  """One observation; lateral values share the containing trace's unit."""

  time_s: float
  target: float
  current: float
  observed_torque: float
  saturated: bool
  override: bool

  def __post_init__(self) -> None:
    values = (self.time_s, self.target, self.current, self.observed_torque)
    if not all(_is_finite(value) for value in values):
      raise ValueError("lateral sample values must be finite numbers")
    if self.time_s < 0:
      raise ValueError("lateral sample time must be nonnegative")
    if type(self.saturated) is not bool or type(self.override) is not bool:
      raise ValueError("saturation and override observations must be booleans")


@dataclass(frozen=True)
class LateralTrace:
  """An immutable trace whose times and observation time share one clock."""

  name: str
  lateral_unit: str
  torque_unit: str
  observed_at_s: float
  samples: tuple[LateralSample, ...]

  def __post_init__(self) -> None:
    if not isinstance(self.name, str) or not self.name.strip():
      raise ValueError("lateral trace name must be nonempty")
    if not all(isinstance(unit, str) and bool(unit.strip()) for unit in (self.lateral_unit, self.torque_unit)):
      raise ValueError("lateral and torque units must be nonempty strings")
    if not _is_finite(self.observed_at_s) or self.observed_at_s < 0:
      raise ValueError("lateral observation time must be finite and nonnegative")
    try:
      samples = tuple(self.samples)
    except TypeError as exc:
      raise ValueError("lateral samples must be an iterable of LateralSample values") from exc
    if len(samples) < 2:
      raise ValueError("a lateral trace requires at least two samples")
    if not all(isinstance(sample, LateralSample) for sample in samples):
      raise ValueError("lateral samples must be LateralSample values")
    if any(later.time_s <= earlier.time_s for earlier, later in pairwise(samples)):
      raise ValueError("lateral sample times must be strictly increasing")
    if samples[-1].time_s > self.observed_at_s:
      raise ValueError("lateral samples cannot postdate their observation")
    object.__setattr__(self, "samples", samples)


@dataclass(frozen=True)
class LateralComparisonConfig:
  """Replay-quality limits, not vehicle or controller tuning constants."""

  max_observation_age_s: float
  max_sample_interval_s: float

  def __post_init__(self) -> None:
    if not _is_finite(self.max_observation_age_s) or self.max_observation_age_s < 0:
      raise ValueError("maximum observation age must be finite and nonnegative")
    if not _is_finite(self.max_sample_interval_s) or self.max_sample_interval_s <= 0:
      raise ValueError("maximum sample interval must be finite and positive")


@dataclass(frozen=True)
class LateralMetrics:
  """Metrics with units identified by ``lateral_unit`` and ``torque_unit``."""

  sample_count: int
  duration_s: float
  lateral_unit: str
  torque_unit: str
  mean_absolute_error_lateral_units: float
  rms_error_lateral_units: float
  peak_absolute_error_lateral_units: float
  mean_absolute_error_rate_lateral_units_per_s: float
  peak_absolute_error_rate_lateral_units_per_s: float
  peak_absolute_target_lateral_units: float
  peak_absolute_current_lateral_units: float
  peak_absolute_observed_torque_torque_units: float
  saturated_sample_count: int
  saturation_sample_fraction: float
  override_sample_count: int
  override_sample_fraction: float


@dataclass(frozen=True)
class LateralComparison:
  """Side-by-side metrics and torque-minus-PID deltas; positive is not better."""

  lateral_unit: str
  torque_unit: str
  pid: LateralMetrics
  torque: LateralMetrics
  mean_absolute_error_delta_lateral_units: float
  rms_error_delta_lateral_units: float
  peak_absolute_error_delta_lateral_units: float
  mean_absolute_error_rate_delta_lateral_units_per_s: float
  peak_absolute_error_rate_delta_lateral_units_per_s: float
  saturation_sample_fraction_delta: float
  override_sample_fraction_delta: float


def _is_finite(value: object) -> bool:
  if isinstance(value, bool):
    return False
  try:
    return math.isfinite(cast(SupportsFloat | SupportsIndex, value))
  except TypeError:
    return False


def lateral_trace_from_records(
  name: str,
  lateral_unit: str,
  torque_unit: str,
  observed_at_s: float,
  records: Iterable[Mapping[str, object]],
) -> LateralTrace:
  """Build a trace from simple mappings, including JSON-decoded fixtures.

  Each record must supply exactly the six ``LateralSample`` fields. Missing
  flags are rejected instead of being interpreted as no saturation/override.
  This function performs no file, vehicle, or network I/O.
  """

  samples = []
  try:
    iterator = iter(records)
  except TypeError as exc:
    raise ValueError("lateral fixture records must be iterable") from exc
  for index, record in enumerate(iterator):
    if not isinstance(record, Mapping):
      raise ValueError(f"lateral fixture record {index} must be a mapping")
    try:
      sample = LateralSample(**cast(Any, record))
    except (TypeError, ValueError) as exc:
      raise ValueError(f"invalid lateral fixture record {index}: {exc}") from exc
    samples.append(sample)
  return LateralTrace(name, lateral_unit, torque_unit, observed_at_s, tuple(samples))


def _validate_replay(trace: LateralTrace, config: LateralComparisonConfig, replayed_at_s: float) -> None:
  age_s = replayed_at_s - trace.observed_at_s
  if age_s < 0:
    raise ValueError(f"{trace.name}: observation postdates replay time")
  if age_s > config.max_observation_age_s:
    raise ValueError(f"{trace.name}: stale lateral observation ({age_s} s)")
  for earlier, later in pairwise(trace.samples):
    interval_s = later.time_s - earlier.time_s
    if interval_s > config.max_sample_interval_s:
      raise ValueError(f"{trace.name}: lateral sample gap exceeds limit ({interval_s} s)")


def _calculate_metrics(trace: LateralTrace) -> LateralMetrics:
  samples = trace.samples
  errors = tuple(sample.current - sample.target for sample in samples)
  absolute_errors = tuple(abs(error) for error in errors)
  error_rates = tuple(
    abs(later_error - earlier_error) / (later.time_s - earlier.time_s)
    for (earlier, later), earlier_error, later_error in zip(pairwise(samples), errors[:-1], errors[1:], strict=True)
  )
  saturated_count = sum(sample.saturated for sample in samples)
  override_count = sum(sample.override for sample in samples)
  count = len(samples)
  return LateralMetrics(
    sample_count=count,
    duration_s=samples[-1].time_s - samples[0].time_s,
    lateral_unit=trace.lateral_unit,
    torque_unit=trace.torque_unit,
    mean_absolute_error_lateral_units=math.fsum(absolute_errors) / count,
    rms_error_lateral_units=math.sqrt(math.fsum(error * error for error in errors) / count),
    peak_absolute_error_lateral_units=max(absolute_errors),
    mean_absolute_error_rate_lateral_units_per_s=math.fsum(error_rates) / len(error_rates),
    peak_absolute_error_rate_lateral_units_per_s=max(error_rates),
    peak_absolute_target_lateral_units=max(abs(sample.target) for sample in samples),
    peak_absolute_current_lateral_units=max(abs(sample.current) for sample in samples),
    peak_absolute_observed_torque_torque_units=max(abs(sample.observed_torque) for sample in samples),
    saturated_sample_count=saturated_count,
    saturation_sample_fraction=saturated_count / count,
    override_sample_count=override_count,
    override_sample_fraction=override_count / count,
  )


def compare_lateral_traces(
  pid: LateralTrace,
  torque: LateralTrace,
  config: LateralComparisonConfig,
  replayed_at_s: float,
) -> LateralComparison:
  """Validate and compare two aligned traces without modifying either input."""

  if not isinstance(pid, LateralTrace) or not isinstance(torque, LateralTrace):
    raise ValueError("PID and torque inputs must be LateralTrace values")
  if not isinstance(config, LateralComparisonConfig):
    raise ValueError("config must be a LateralComparisonConfig")
  if not _is_finite(replayed_at_s) or replayed_at_s < 0:
    raise ValueError("replay time must be finite and nonnegative")
  if pid.lateral_unit != torque.lateral_unit:
    raise ValueError("PID and torque lateral units must match exactly")
  if pid.torque_unit != torque.torque_unit:
    raise ValueError("PID and torque observed-torque units must match exactly")
  pid_times = tuple(sample.time_s for sample in pid.samples)
  torque_times = tuple(sample.time_s for sample in torque.samples)
  if pid_times != torque_times:
    raise ValueError("PID and torque sample times must be identical")
  _validate_replay(pid, config, replayed_at_s)
  _validate_replay(torque, config, replayed_at_s)

  pid_metrics = _calculate_metrics(pid)
  torque_metrics = _calculate_metrics(torque)
  return LateralComparison(
    lateral_unit=pid.lateral_unit,
    torque_unit=pid.torque_unit,
    pid=pid_metrics,
    torque=torque_metrics,
    mean_absolute_error_delta_lateral_units=(
      torque_metrics.mean_absolute_error_lateral_units - pid_metrics.mean_absolute_error_lateral_units
    ),
    rms_error_delta_lateral_units=torque_metrics.rms_error_lateral_units - pid_metrics.rms_error_lateral_units,
    peak_absolute_error_delta_lateral_units=(
      torque_metrics.peak_absolute_error_lateral_units - pid_metrics.peak_absolute_error_lateral_units
    ),
    mean_absolute_error_rate_delta_lateral_units_per_s=(
      torque_metrics.mean_absolute_error_rate_lateral_units_per_s - pid_metrics.mean_absolute_error_rate_lateral_units_per_s
    ),
    peak_absolute_error_rate_delta_lateral_units_per_s=(
      torque_metrics.peak_absolute_error_rate_lateral_units_per_s - pid_metrics.peak_absolute_error_rate_lateral_units_per_s
    ),
    saturation_sample_fraction_delta=torque_metrics.saturation_sample_fraction - pid_metrics.saturation_sample_fraction,
    override_sample_fraction_delta=torque_metrics.override_sample_fraction - pid_metrics.override_sample_fraction,
  )
