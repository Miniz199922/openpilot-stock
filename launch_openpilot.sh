#!/usr/bin/env bash

# Apply jvePilot patches before starting
if [ -x jvePilot/apply_patches.sh ]; then
  bash jvePilot/apply_patches.sh
fi

exec ./launch_chffrplus.sh
