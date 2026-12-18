from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.lateral import apply_meas_steer_torque_limits
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.values import CAR, RAM_CARS, CarControllerParams
from opendbc.car.interfaces import CarControllerBase

GearShifter = structs.CarState.GearShifter

# Same Chrysler brake message. Ram is not included.
_BRAKE_HOLD_CARS = {
  CAR.JEEP_GRAND_CHEROKEE,
  CAR.JEEP_GRAND_CHEROKEE_2019,
  CAR.CHRYSLER_PACIFICA_2018,
  CAR.CHRYSLER_PACIFICA_2018_HYBRID,
  CAR.CHRYSLER_PACIFICA_2019_HYBRID,
  CAR.CHRYSLER_PACIFICA_2020,
}
# Jeep, Pacifica, and Ram share the same set + / set - buttons.
_CRUISE_STEP_CARS = {
  CAR.JEEP_GRAND_CHEROKEE,
  CAR.JEEP_GRAND_CHEROKEE_2019,
  CAR.CHRYSLER_PACIFICA_2018,
  CAR.CHRYSLER_PACIFICA_2018_HYBRID,
  CAR.CHRYSLER_PACIFICA_2019_HYBRID,
  CAR.CHRYSLER_PACIFICA_2020,
  CAR.RAM_1500_5TH_GEN,
  CAR.RAM_HD_5TH_GEN,
}

# 2 mph. Below this, LKAS stays off so the wheel is light while creeping.
JVE_CRAWL_SPEED = 2.0 * 0.44704
# Parking-lot turn: under 8 mph with the wheel already well off center.
JVE_PARK_SPEED = 8.0 * 0.44704
JVE_PARK_ANGLE = 45.0
JVE_HARD_ANGLE = 180.0
# First 5 seconds at 100 Hz. Same window the beta used to tap ACC On.
JVE_ACC_ON_FRAMES = 500
# EPS faults if the control bit rises the same frame torque appears.
JVE_BIT_DELAY = 70


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0

    self.hud_count = 0
    self.next_lkas_control_change = 0
    self.lkas_control_bit_prev = False
    self.last_button_frame = 0
    self.auto_enable_acc = True
    self._cal_sm = None
    self._cal_status = None
    self._cal_failed = False

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)
    self.brake_hold_decel = 0.0
    self.last_das_3_counter = -1
    self._brake_hold_on = False
    self._bh_params = None
    self._cruise_step_5 = False
    self._step_params = None
    self._set_up_since = None
    self._set_dn_since = None
    self._extra_pulses = 0
    self._extra_kind = None
    self._extra_last = 0

  def _calibration_done(self):
    """LKAS stays off only while 1.0 reports the camera is not calibrated."""
    if self._cal_failed:
      return True
    if self._cal_sm is None:
      try:
        from openpilot.cereal import log
        import openpilot.cereal.messaging as messaging
        self._cal_status = log.ExtrinsicsCalibration.Status.calibrated
        self._cal_sm = messaging.SubMaster(['extrinsicsCalibration'])
      except Exception:
        self._cal_failed = True
        return True
    try:
      self._cal_sm.update(0)
      if self._cal_sm.seen['extrinsicsCalibration']:
        return self._cal_sm['extrinsicsCalibration'].calStatus == self._cal_status
    except Exception:
      self._cal_failed = True
      return True
    return True

  def update(self, CC, CS, now_nanos):
    can_sends = []

    relax = self._relax_wheel(CS)
    # latActive is what actually carries the path torque. The control bit alone
    # only makes this EPS stiff, which is the heavy wheel that does not follow.
    lat = bool(CC.latActive) and self._calibration_done() and not relax

    # cruise buttons. Not gated on calibration, so ACC still comes on at start.
    if (self.frame - self.last_button_frame) * DT_CTRL > 0.05:
      das_bus = 2 if self.CP.carFingerprint in RAM_CARS else 0

      if CC.cruiseControl.cancel:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, cancel=True))

      elif CC.cruiseControl.resume and CS.out.standstill:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, resume=True))

      elif self.auto_enable_acc and self.frame < JVE_ACC_ON_FRAMES and not CS.out.cruiseState.available:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, acc_on=True))
      elif CS.out.cruiseState.available:
        self.auto_enable_acc = False

      try:
        self._speed_step(CS, can_sends, das_bus)
      except Exception:
        pass

    # HUD alerts. Green only while the bit is really commanding.
    if self.frame % 25 == 0:
      if CS.lkas_car_model != -1:
        lat_available = lat and CS.out.gearShifter == GearShifter.drive
        cruise_available = bool(CS.out.cruiseState.available)
        can_sends.append(chryslercan.create_lkas_hud(
          self.packer, self.CP, lat and self.lkas_control_bit_prev, CC.hudControl.visualAlert,
          self.hud_count, CS.lkas_car_model, CS.auto_high_beam,
          lat_available, cruise_available))
        self.hud_count += 1

    # steering. Same shape as the beta: bit follows lat, torque only with the bit,
    # White Panda control bit on every frame, active bit only while steering.
    if self.frame % self.params.STEER_STEP == 0:
      lkas_control_bit = lat
      if lkas_control_bit and not self.lkas_control_bit_prev:
        if self.next_lkas_control_change == 0:
          self.next_lkas_control_change = self.frame + JVE_BIT_DELAY
      else:
        if not lkas_control_bit:
          self.next_lkas_control_change = 0
      if lkas_control_bit and self.frame < self.next_lkas_control_change:
        lkas_control_bit = False
      self.lkas_control_bit_prev = lkas_control_bit

      apply_torque = 0
      if lat and lkas_control_bit:
        new_torque = int(round(CC.actuators.torque * self.params.STEER_MAX))
        apply_torque = apply_meas_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorqueEps, self.params)
      self.apply_torque_last = apply_torque

      lkas_msg = chryslercan.create_lkas_command(self.packer, self.CP, int(apply_torque), lkas_control_bit)
      can_sends.append(chryslercan.apply_white_panda_bits(lkas_msg, lat))

    # Brake hold is off unless the Developer switch is on. A failure here
    # must not change the steering command above.
    try:
      self._brake_hold(CC, CS, can_sends)
    except Exception:
      pass

    self.frame += 1

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    return new_actuators, can_sends

  def _relax_wheel(self, CS):
    """Wheel stays light in park, reverse, neutral, belt off, and a slow parking turn."""
    gear = CS.out.gearShifter
    if gear in (GearShifter.park, GearShifter.reverse, GearShifter.neutral):
      return True
    if bool(CS.out.seatbeltUnlatched) or bool(CS.out.standstill):
      return True
    angle = abs(CS.out.steeringAngleDeg)
    if angle > JVE_HARD_ANGLE:
      return True
    if CS.out.vEgo < JVE_CRAWL_SPEED:
      return True
    if CS.out.vEgo < JVE_PARK_SPEED and angle > JVE_PARK_ANGLE:
      return True
    return False

  def _brake_hold_enabled(self):
    if self.CP.carFingerprint not in _BRAKE_HOLD_CARS:
      return False
    if self._bh_params is None or self.frame % 50 == 0:
      from openpilot.common.params import Params
      if self._bh_params is None:
        self._bh_params = Params()
      self._brake_hold_on = self._bh_params.get_bool("BrakeHold")
    return self._brake_hold_on

  def _brake_hold(self, CC, CS, can_sends):
    """Beta chill-mode hold. After ACC has stopped the Jeep, keep the brake
    until the driver presses the gas, the brake, or cancel."""
    if not self._brake_hold_enabled():
      CS.brake_hold = False
      return
    das = CS.das_3
    if not das or "COUNTER" not in das:
      return
    changed = das["COUNTER"] != self.last_das_3_counter
    self.last_das_3_counter = das["COUNTER"]

    if (not CS.brake_hold and CS.cruise_active_actual and CS.acc_decelerating
        and CS.out.standstill and CS.forward_gear):
      CS.brake_hold = True

    if CS.brake_hold and (
      not CC.enabled or not CS.out.cruiseState.enabled
      or CS.acc_accelerating or not CS.out.standstill
      or CC.cruiseControl.cancel or bool(getattr(CS, "acc_cancel", False))
      or CS.out.gasPressed or CS.out.brakePressed or not CS.forward_gear
    ):
      CS.brake_hold = False
      return

    if not CS.brake_hold:
      return
    if CS.cruise_active_actual:
      self.brake_hold_decel = min(self.brake_hold_decel, das.get("ACC_DECEL", 0.0)) if CS.out.standstill else -2.0
    else:
      can_sends.append(chryslercan.das_3_command(
        self.packer, 2 if changed else 3, False, False, None, 2, False,
        self.brake_hold_decel, False, das))

  def _speed_step_enabled(self):
    if self.CP.carFingerprint not in _CRUISE_STEP_CARS:
      return False
    if self._step_params is None or self.frame % 50 == 0:
      from openpilot.common.params import Params
      if self._step_params is None:
        self._step_params = Params()
      self._cruise_step_5 = self._step_params.get_bool("CruiseStep5")
    return self._cruise_step_5

  def _speed_step(self, CS, can_sends, das_bus):
    """Tap is 5 mph, hold is 1. The car already does the opposite."""
    if not self._speed_step_enabled():
      self._set_up_since = None
      self._set_dn_since = None
      self._extra_pulses = 0
      return
    now = self.frame * DT_CTRL
    up = bool(getattr(CS, "acc_set_up", False))
    down = bool(getattr(CS, "acc_set_down", False))
    self._note_set_button(up, "_set_up_since", "up", now)
    self._note_set_button(down, "_set_dn_since", "down", now)
    if not self._extra_pulses or up or down:
      return
    phase = getattr(self, "_click_phase", "down")
    until = getattr(self, "_phase_until", 0.0)
    if phase == "down":
      if until == 0.0:
        self._phase_until = now + 0.12
        until = self._phase_until
      can_sends.append(chryslercan.create_cruise_buttons(
        self.packer, self._next_button_counter(CS), das_bus,
        accel=self._extra_kind == "up", decel=self._extra_kind == "down"))
      if now >= until:
        self._click_phase = "up"
        self._phase_until = now + 0.10
    elif now >= until:
      can_sends.append(chryslercan.create_cruise_buttons(
        self.packer, self._next_button_counter(CS), das_bus))
      self._extra_pulses -= 1
      self._click_phase = "down"
      self._phase_until = 0.0

  def _next_button_counter(self, CS):
    live = int(getattr(CS, "button_counter", 0))
    current = getattr(self, "_btn_counter", live)
    if current <= live:
      current = live
    current = (current + 1) & 0xF
    self._btn_counter = current
    return current

  def _note_set_button(self, pressed, since_name, kind, now):
    since = getattr(self, since_name)
    if pressed and since is None:
      setattr(self, since_name, now)
    elif not pressed and since is not None:
      held = now - since
      setattr(self, since_name, None)
      if self._extra_pulses:
        return
      # Tap: the car moved 1, add 4. Hold: the car moved 5, take 4 back.
      if held < 0.50:
        self._extra_kind = kind
      else:
        self._extra_kind = "down" if kind == "up" else "up"
      self._extra_pulses = 4
      self._click_phase = "down"
      self._phase_until = 0.0
