#!/usr/bin/env bash
# Auto-apply jvePilot patches on startup so fresh installs just work
cd "$(dirname "$0")/.." || exit 0

if [ -f jvePilot/overlay/carcontroller_always_on_brakehold.py ]; then
  cp -f jvePilot/overlay/carcontroller_always_on_brakehold.py \
        opendbc_repo/opendbc/car/chrysler/carcontroller.py 2>/dev/null || true
fi

# Parking relax is a snippet; for now we rely on the carstate edit being done once
# or we can expand this later to patch in place
