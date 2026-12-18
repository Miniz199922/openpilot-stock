#!/usr/bin/env bash
# Copy the jvePilot Chrysler files into the opendbc checkout on every boot.
cd "$(dirname "$0")/.." || exit 0

OVER=jvePilot/overlay/opendbc/car/chrysler
DEST=opendbc_repo/opendbc/car/chrysler
if [ -d "$OVER" ] && [ -d "$DEST" ]; then
  cp -f "$OVER/carcontroller.py" "$DEST/carcontroller.py"
  cp -f "$OVER/chryslercan.py" "$DEST/chryslercan.py"
  cp -f "$OVER/interface.py" "$DEST/interface.py"
fi

# Parking relax, under 4 mph with the wheel turned. Once only.
CS=$DEST/carstate.py
if [ -f "$CS" ] && ! grep -q "low_speed_and_turning" "$CS" 2>/dev/null; then
  sed -i '/self.lkas_car_model = -1/a \    self.above_steer_angle_alert = False' "$CS" 2>/dev/null || true
  sed -i 's/ret.steerFaultTemporary = cp.vl\["EPS_2"\]\["LKAS_TEMPORARY_FAULT"\] == 1/      # jvePilot parking relax\n      if abs(ret.steeringAngleDeg) > 200:\n        self.above_steer_angle_alert = True\n      elif abs(ret.steeringAngleDeg) < 180:\n        self.above_steer_angle_alert = False\n      try:\n        backward = cp.vl["ESP_6"]["MOVING_FORWARD"] == 0 and ret.vEgoRaw > 0\n      except Exception:\n        backward = False\n      low_speed_and_turning = ret.vEgoRaw < 1.788 and abs(ret.steeringAngleDeg) > 45\n      ret.steerFaultTemporary = (\n        cp.vl["EPS_2"]["LKAS_TEMPORARY_FAULT"] == 1 or\n        cp.vl["EPS_2"]["LKAS_STATE"] == 12 or\n        self.above_steer_angle_alert or\n        backward or\n        low_speed_and_turning\n      )/' "$CS" 2>/dev/null || true
fi

# Brake hold, same method as the beta. Re-applied every boot so an older
# patch cannot leave the latch out. Steering is not touched.
if [ -f "$CS" ]; then
  python3 - "$CS" << 'PY'
import sys
p = sys.argv[1]
t = open(p).read()
old_init = "    self.distance_button = 0\n"
init = """    self.brake_hold = False
    self.das_3 = {}
    self.acc_accelerating = False
    self.acc_decelerating = False
    self.cruise_active_actual = False
    self.forward_gear = False
    self._brake_hold_on = False
    self._bh_params = None
    self._bh_frame = 0
"""
if "self.brake_hold = False" not in t and old_init in t:
    t = t.replace(old_init, old_init + init, 1)
anchor = '    ret.cruiseState.standstill = cp_cruise.vl["DAS_3"]["ACC_STANDSTILL"] == 1\n'
fault = '    ret.accFaulted = cp_cruise.vl["DAS_3"]["ACC_FAULTED"] != 0\n'
i = t.find(anchor)
j = t.find(fault)
if i < 0 or j < i:
    sys.exit(0)
block = '''    # jve brake hold state. Steering does not use this.
    self.das_3 = dict(cp_cruise.vl["DAS_3"])
    self.acc_accelerating = self.das_3.get("ENGINE_TORQUE_REQUEST_MAX", 0) == 1
    self.acc_decelerating = self.das_3.get("ACC_DECEL_REQ", 0) == 1
    self.cruise_active_actual = self.das_3.get("ACC_ACTIVE", 0) == 1
    _stopped = []
    for _name in ("park", "reverse", "neutral", "unknown"):
      if hasattr(structs.CarState.GearShifter, _name):
        _stopped.append(getattr(structs.CarState.GearShifter, _name))
    self.forward_gear = ret.gearShifter not in tuple(_stopped)
    self._bh_frame = getattr(self, "_bh_frame", 0) + 1
    if getattr(self, "_bh_params", None) is None or self._bh_frame % 50 == 0:
      try:
        from openpilot.common.params import Params
        from opendbc.car.chrysler.values import CAR
        if getattr(self, "_bh_params", None) is None:
          self._bh_params = Params()
        self._brake_hold_on = self._bh_params.get_bool("BrakeHold") and self.CP.carFingerprint in (
          CAR.JEEP_GRAND_CHEROKEE, CAR.JEEP_GRAND_CHEROKEE_2019,
          CAR.CHRYSLER_PACIFICA_2018, CAR.CHRYSLER_PACIFICA_2018_HYBRID,
          CAR.CHRYSLER_PACIFICA_2019_HYBRID, CAR.CHRYSLER_PACIFICA_2020)
      except Exception:
        self._brake_hold_on = False
    if not getattr(self, "_brake_hold_on", False):
      self.brake_hold = False
    elif (not self.brake_hold and self.cruise_active_actual and self.forward_gear
          and not ret.gasPressed and not ret.brakePressed
          and (ret.vEgo < 0.5 or ret.cruiseState.standstill)):
      self.brake_hold = True
    if self.brake_hold and (ret.gasPressed or ret.brakePressed or not self.forward_gear or ret.vEgo > 1.0):
      self.brake_hold = False
    # The wheels still read about 0.1 mph when the Jeep is stopped, so the
    # stock standstill bit stays off. Keep cruise on anyway.
    if self.brake_hold and self.forward_gear and ret.vEgo < 1.0 and not ret.cruiseState.enabled:
      ret.cruiseState.enabled = True
      ret.cruiseState.available = True
      ret.cruiseState.standstill = True
    try:
      self.acc_cancel = cp.vl["CRUISE_BUTTONS"]["ACC_Cancel"] == 1
    except Exception:
      self.acc_cancel = False
'''
t = t[:i + len(anchor)] + block + t[j:]
open(p, "w").write(t)
PY
fi

# Set + / set - button state, so a tap can step 5 mph. Once only.
if [ -f "$CS" ] && ! grep -q "jve set speed buttons" "$CS" 2>/dev/null; then
  python3 - "$CS" << 'PY'
import sys
p = sys.argv[1]
t = open(p).read()
old = '    self.button_counter = cp.vl["CRUISE_BUTTONS"]["COUNTER"]\n'
new = old + '''    # jve set speed buttons
    try:
      self.acc_set_up = cp.vl["CRUISE_BUTTONS"]["ACC_Accel"] == 1
      self.acc_set_down = cp.vl["CRUISE_BUTTONS"]["ACC_Decel"] == 1
    except Exception:
      self.acc_set_up = False
      self.acc_set_down = False
'''
if old not in t:
    sys.exit(0)
open(p, "w").write(t.replace(old, new, 1))
PY
fi

# If an earlier boot added the bare button reads, wrap them so a Ram
# without those signals cannot take the car down.
if [ -f "$CS" ] && grep -q 'self.acc_set_up = cp.vl\["CRUISE_BUTTONS"\]\["ACC_Accel"\] == 1' "$CS" 2>/dev/null; then
  python3 - "$CS" << 'PY'
import sys
p = sys.argv[1]
t = open(p).read()
old = '''    # jve set speed buttons
    self.acc_set_up = cp.vl["CRUISE_BUTTONS"]["ACC_Accel"] == 1
    self.acc_set_down = cp.vl["CRUISE_BUTTONS"]["ACC_Decel"] == 1
'''
new = '''    # jve set speed buttons
    try:
      self.acc_set_up = cp.vl["CRUISE_BUTTONS"]["ACC_Accel"] == 1
      self.acc_set_down = cp.vl["CRUISE_BUTTONS"]["ACC_Decel"] == 1
    except Exception:
      self.acc_set_up = False
      self.acc_set_down = False
'''
if old not in t:
    sys.exit(0)
open(p, "w").write(t.replace(old, new, 1))
PY
fi

# Panda safety. SConstruct copies these before the firmware build. This copy
# keeps a later manual scons in sync with the same files.
SAFE_OVER=jvePilot/overlay/opendbc/safety
SAFE_DEST=opendbc_repo/opendbc/safety
if [ -d "$SAFE_OVER" ] && [ -d "$SAFE_DEST" ]; then
  cp -f "$SAFE_OVER/safety.h" "$SAFE_DEST/safety.h"
  cp -f "$SAFE_OVER/modes/chrysler.h" "$SAFE_DEST/modes/chrysler.h"
  cp -f "$SAFE_OVER/modes/chrysler_cusw.h" "$SAFE_DEST/modes/chrysler_cusw.h"
fi
