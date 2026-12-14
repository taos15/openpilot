"""Select the JVE steering tune without changing steering authority."""

from opendbc.car.chrysler.values import CAR
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.structs import car


def apply_jve_lateral_tune(cp: car.CarParams) -> None:
  """Reuse the existing torque calibration for the Pacifica Hybrid platform.

  Upstream shares this fingerprint across model years 2019-25. Leave the
  stock ACC engagement, speed envelope, and Panda safety configuration alone.
  """
  if (cp.carFingerprint == CAR.CHRYSLER_PACIFICA_2019_HYBRID and cp.brand == "chrysler" and not cp.passive
      and not cp.dashcamOnly and cp.pcmCruise and not cp.openpilotLongitudinalControl
      and cp.steerControlType == car.CarParams.SteerControlType.torque and cp.lateralTuning.which() == "pid"):
    CarInterfaceBase.configure_torque_tune(cp.carFingerprint, cp.lateralTuning)
