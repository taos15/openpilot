from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL
from opendbc.car.lateral import apply_meas_steer_torque_limits
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.values import CUSW_CARS, RAM_CARS, CarControllerParams, ChryslerFlags
from opendbc.car.chrysler.pachypilot_acc import PachypilotAccController, pachypilot_acc_enabled
from opendbc.car.interfaces import CarControllerBase


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0

    self.hud_count = 0
    self.last_lkas_falling_edge = 0
    self.lkas_control_bit_prev = False
    self.last_button_frame = 0

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)
    self._pachypilot_acc: PachypilotAccController | None = None

  def _get_pachypilot_acc_controller(self) -> PachypilotAccController | None:
    if not pachypilot_acc_enabled(self.CP):
      self._pachypilot_acc = None
      return None
    if self._pachypilot_acc is None:
      self._pachypilot_acc = PachypilotAccController(self.CP)
    return self._pachypilot_acc

  def set_pachypilot_cruise_targets(self, *, speed_mps: float | None, gap_bars: int | None, is_metric: bool) -> None:
    controller = self._get_pachypilot_acc_controller()
    if controller is not None:
      controller.set_targets(speed_mps=speed_mps, gap_bars=gap_bars, is_metric=is_metric)

  def update(self, CC, CS, now_nanos):
    can_sends = []

    lkas_active = CC.latActive and self.lkas_control_bit_prev

    # cruise buttons
    stock_button_ready = (self.frame - self.last_button_frame) * DT_CTRL > 0.05
    pachypilot_acc = self._get_pachypilot_acc_controller()
    pachypilot_button = pachypilot_acc.update(CC, CS, now_nanos, stock_button_ready) if pachypilot_acc is not None else None
    if stock_button_ready:
      das_bus = 2 if self.CP.carFingerprint in RAM_CARS else 0

      # ACC cancellation always takes precedence over resume and adapter requests.
      if CC.cruiseControl.cancel:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, cancel=True))
        if pachypilot_acc is not None:
          CS._pachypilot_acc_note_cruise_button_tx(now_nanos, CS.button_counter + 1, cancel=True)

      # ACC resume from standstill
      elif CC.cruiseControl.resume:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, resume=True))
        if pachypilot_acc is not None:
          CS._pachypilot_acc_note_cruise_button_tx(now_nanos, CS.button_counter + 1, resume=True)

      elif pachypilot_button is not None:
        button_values = {pachypilot_button: True}
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, **button_values))
        if pachypilot_acc is not None:
          CS._pachypilot_acc_note_cruise_button_tx(now_nanos, CS.button_counter + 1, **button_values)

    # HUD alerts
    if self.frame % 25 == 0:
      if CS.lkas_car_model != -1:
        can_sends.append(chryslercan.create_lkas_hud(self.packer, self.CP, lkas_active, CC.hudControl.visualAlert,
                                                     self.hud_count, CS.lkas_car_model, CS.auto_high_beam))
        self.hud_count += 1

    # steering
    if self.frame % self.params.STEER_STEP == 0:

      # TODO: can we make this more sane? why is it different for all the cars?
      lkas_control_bit = self.lkas_control_bit_prev
      if CS.out.vEgo > self.CP.minSteerSpeed:
        lkas_control_bit = True
      elif self.CP.flags & ChryslerFlags.HIGHER_MIN_STEERING_SPEED:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 3.0):
          lkas_control_bit = False
      elif self.CP.carFingerprint in RAM_CARS:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 0.5):
          lkas_control_bit = False
      elif self.CP.carFingerprint in CUSW_CARS:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 2.0):
          lkas_control_bit = False

      # EPS faults if LKAS re-enables too quickly
      lkas_control_bit = lkas_control_bit and (self.frame - self.last_lkas_falling_edge > 200)

      if not lkas_control_bit and self.lkas_control_bit_prev:
        self.last_lkas_falling_edge = self.frame
      self.lkas_control_bit_prev = lkas_control_bit

      # steer torque
      new_torque = int(round(CC.actuators.torque * self.params.STEER_MAX))
      apply_torque = apply_meas_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorqueEps, self.params)
      if not lkas_active or not lkas_control_bit:
        apply_torque = 0
      self.apply_torque_last = apply_torque

      can_sends.append(chryslercan.create_lkas_command(self.packer, self.CP, int(apply_torque), lkas_control_bit))

    self.frame += 1

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    return new_actuators, can_sends
