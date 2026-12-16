from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.lateral import apply_meas_steer_torque_limits
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.values import RAM_CARS, CarControllerParams
from opendbc.car.interfaces import CarControllerBase

GearShifter = structs.CarState.GearShifter

# 2 mph. Below this, LKAS/White Panda stays off (creep and parking).
JVE_CRAWL_SPEED = 2.0 * 0.44704
# Parking-lot turn: under 8 mph with the wheel already well off center.
JVE_PARK_SPEED = 8.0 * 0.44704
JVE_PARK_ANGLE = 45.0
# Hard lock. Never command LKAS here.
JVE_HARD_ANGLE = 180.0
# First 5 seconds at 100 Hz. Same window the beta used to tap ACC On.
JVE_ACC_ON_FRAMES = 500
# Jeep EPS accepts LKAS on its own above ~39 mph. Spoof only below that.
JVE_SPOOF_ON = 16.0    # 36 mph
JVE_SPOOF_OFF = 18.0   # 40 mph


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0

    self.hud_count = 0
    self.last_lkas_falling_edge = 0
    self.lkas_control_bit_prev = False
    self.last_button_frame = 0
    self.wp_on_since = None
    self.wp_speed = True
    # On by default. There is no jvePilot params key on stock 1.0.
    self.auto_enable_acc = True
    self._cal_sm = None
    self._cal_status = None
    self._cal_failed = False

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)

  def _calibration_done(self):
    """LKAS stays off only while 1.0 reports the camera is not calibrated.

    Version 1.0 publishes extrinsicsCalibration. liveCalibration is not that
    status, so blocking on it left LKAS off after training had finished.
    """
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
    # No sample yet. Do not hold LKAS off on a missing message.
    return True

  def update(self, CC, CS, now_nanos):
    can_sends = []

    relax = self._relax_wheel(CS)
    calibrated = self._calibration_done()
    # ACC on means LKAS on, including under 39 mph, but not while calibrating.
    lkas_wanted = calibrated and (bool(CC.enabled) or bool(CS.out.cruiseState.available)) and not relax
    lkas_active = lkas_wanted and self.lkas_control_bit_prev

    # cruise buttons. Not gated on calibration, so ACC still comes on at start.
    if (self.frame - self.last_button_frame) * DT_CTRL > 0.05:
      das_bus = 2 if self.CP.carFingerprint in RAM_CARS else 0

      if CC.cruiseControl.cancel:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, cancel=True))

      elif CC.cruiseControl.resume:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, resume=True))

      elif self.auto_enable_acc and self.frame < JVE_ACC_ON_FRAMES and not CS.out.cruiseState.available:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, acc_on=True))
      elif CS.out.cruiseState.available:
        self.auto_enable_acc = False

    # HUD alerts
    if self.frame % 25 == 0:
      if CS.lkas_car_model != -1:
        lat_available = calibrated and not relax and CS.out.gearShifter == GearShifter.drive
        cruise_available = bool(CS.out.cruiseState.available)
        can_sends.append(chryslercan.create_lkas_hud(
          self.packer, self.CP, lkas_active, CC.hudControl.visualAlert,
          self.hud_count, CS.lkas_car_model, CS.auto_high_beam,
          lat_available, cruise_available))
        self.hud_count += 1

    # steering
    if self.frame % self.params.STEER_STEP == 0:
      # Spoof only under the EPS floor. Above ~40 mph the Jeep accepts LKAS
      # at the real speed, so the command must stay on with the spoof off.
      if CS.out.vEgo < JVE_SPOOF_ON:
        self.wp_speed = True
      elif CS.out.vEgo > JVE_SPOOF_OFF:
        self.wp_speed = False
      want_wp = lkas_wanted and self.wp_speed
      if want_wp:
        if self.wp_on_since is None:
          self.wp_on_since = self.frame
      else:
        self.wp_on_since = None
      wp_ready = self.wp_on_since is not None and (self.frame - self.wp_on_since) > 150

      if not self.wp_speed or self.lkas_control_bit_prev:
        lkas_control_bit = bool(lkas_wanted)
      else:
        # First enable under the floor waits until the spoof has been on 1.5s.
        lkas_control_bit = bool(lkas_wanted) and wp_ready

      # EPS faults if LKAS re-enables too quickly
      lkas_control_bit = lkas_control_bit and (self.frame - self.last_lkas_falling_edge > 50)

      if not lkas_control_bit and self.lkas_control_bit_prev:
        self.last_lkas_falling_edge = self.frame
      self.lkas_control_bit_prev = lkas_control_bit

      new_torque = int(round(CC.actuators.torque * self.params.STEER_MAX))
      apply_torque = apply_meas_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorqueEps, self.params)
      if not lkas_wanted or not lkas_control_bit:
        apply_torque = 0
      # The EPS is being told it is at 40 mph. Full torque at a real 8 mph
      # drives the wheel past the path. Ease it off only at parking-lot speed.
      if want_wp and CS.out.vEgo < 12.0:
        apply_torque = int(apply_torque * max(0.35, CS.out.vEgo / 9.0))
      self.apply_torque_last = apply_torque

      lkas_msg = chryslercan.create_lkas_command(self.packer, self.CP, int(apply_torque), lkas_control_bit)
      can_sends.append(chryslercan.apply_white_panda_bits(lkas_msg, want_wp))

    self.frame += 1

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    return new_actuators, can_sends

  @staticmethod
  def _is_reverse(CS):
    return CS.out.gearShifter == GearShifter.reverse

  def _relax_wheel(self, CS):
    """Wheel stays light in reverse, at a crawl, and in a slow parking turn."""
    if self._is_reverse(CS) or bool(CS.out.seatbeltUnlatched):
      return True
    angle = abs(CS.out.steeringAngleDeg)
    if angle > JVE_HARD_ANGLE:
      return True
    if CS.out.vEgo < JVE_CRAWL_SPEED:
      return True
    if CS.out.vEgo < JVE_PARK_SPEED and angle > JVE_PARK_ANGLE:
      return True
    return False
