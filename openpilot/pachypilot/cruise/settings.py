"""PachyPilot stock-ACC policy settings and the JVE yellow defaults."""

from dataclasses import dataclass

from openpilot.common.constants import CV
from openpilot.pachypilot.cruise.policy import APRIL_MAX_FUTURE_DECEL_MPS, CruisePolicyConfig
from openpilot.pachypilot.replay.policy import AutoFollowConfig, EngagementGuardConfig
from openpilot.pachypilot.replay.reference import JveCurveConfig, JveEcoConfig, JveFutureConfig, JveHybridConfig

STOCK_ACC_TEST_PARAM = "PachyPilotStockAccTest"
AUTO_FOLLOW_PARAM = "jvePilot.settings.autoFollow"
ECO_PARAM = "jvePilot.settings.accEco"
CURVE_PARAM = "jvePilot.settings.slowInCurves"


@dataclass(frozen=True)
class CruiseSettings:
  metric: bool
  auto_follow: bool = True
  eco_level: int = 1
  slow_in_curves: bool = True

  def policy_config(self) -> CruisePolicyConfig:
    units_per_mps = CV.MS_TO_KPH if self.metric else CV.MS_TO_MPH
    eco = None
    if self.eco_level in (1, 2):
      eco = JveEcoConfig({1: 7.0, 2: 5.0}[self.eco_level], 0.08, 20 * CV.MPH_TO_MS, 2.0, CV.MPH_TO_MS)
    return CruisePolicyConfig(
      hybrid=JveHybridConfig(
        future=JveFutureConfig(4.0, 10 * CV.MPH_TO_MS, APRIL_MAX_FUTURE_DECEL_MPS, 0.5 * CV.KPH_TO_MS, 3 * CV.MPH_TO_MS),
        decrease_hysteresis_mps=0.75 * CV.MPH_TO_MS,
        display_round_to_unit=units_per_mps,
        display_unit_mps=1.0 / units_per_mps,
        minimum_set_speed_mps=30 * CV.KPH_TO_MS if self.metric else 20 * CV.MPH_TO_MS,
        eco=eco,
      ),
      auto_follow=AutoFollowConfig((15 * CV.MPH_TO_MS, 30 * CV.MPH_TO_MS, 65 * CV.MPH_TO_MS), 3 * CV.MPH_TO_MS),
      engagement=EngagementGuardConfig(max_policy_input_age_s=0.25, max_engagement_observation_age_s=0.25),
    )


# Exactly one dedicated speed-cap policy for stock ACC; do not feed the
# upstream final acceleration candidate (which already includes CurveSpeed).
CURVE_CONFIG = JveCurveConfig(2.975, 0.0375, 2.0, 1.0, 1e-4)
