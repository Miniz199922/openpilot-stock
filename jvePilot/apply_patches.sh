#!/usr/bin/env bash
# Auto-apply jvePilot patches on startup so fresh installs just work
cd "$(dirname "$0")/.." || exit 0

# Brake hold
if [ -f jvePilot/overlay/carcontroller_always_on_brakehold.py ]; then
  cp -f jvePilot/overlay/carcontroller_always_on_brakehold.py \
        opendbc_repo/opendbc/car/chrysler/carcontroller.py 2>/dev/null || true
fi

# Parking relax — insert the 4 mph logic if not already present
CS=opendbc_repo/opendbc/car/chrysler/carstate.py
if [ -f "$CS" ] && ! grep -q "low_speed_and_turning" "$CS" 2>/dev/null; then
  # Add the flag in __init__
  sed -i '/self.lkas_car_model = -1/a \    self.above_steer_angle_alert = False' "$CS" 2>/dev/null || true
  # Replace the stock temporary fault line (non-RAM path)
  sed -i 's/ret.steerFaultTemporary = cp.vl\["EPS_2"\]\["LKAS_TEMPORARY_FAULT"\] == 1/      # jvePilot parking relax\n      if abs(ret.steeringAngleDeg) > 200:\n        self.above_steer_angle_alert = True\n      elif abs(ret.steeringAngleDeg) < 180:\n        self.above_steer_angle_alert = False\n      try:\n        backward = cp.vl["ESP_6"]["MOVING_FORWARD"] == 0 and ret.vEgoRaw > 0\n      except Exception:\n        backward = False\n      low_speed_and_turning = ret.vEgoRaw < 1.788 and abs(ret.steeringAngleDeg) > 45\n      ret.steerFaultTemporary = (\n        cp.vl["EPS_2"]["LKAS_TEMPORARY_FAULT"] == 1 or\n        cp.vl["EPS_2"]["LKAS_STATE"] == 12 or\n        self.above_steer_angle_alert or\n        backward or\n        low_speed_and_turning\n      )/' "$CS" 2>/dev/null || true
fi
