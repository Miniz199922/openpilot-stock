# jvePilot on openpilot 1.0

This branch is stock openpilot 1.0 plus a boot overlay. You do not edit files on the comma.

Install:

https://installer.comma.ai/Miniz199922/openpilot-stock/jvePilot-1.0

The first boot compiles the panda safety change. That is slower than a normal reboot. Later boots are normal.

What the overlay turns on:

- ACC On by itself for the first 5 seconds after openpilot starts, until the car reports ACC available.
- White Panda bits on the LKAS message. WP stays active only while openpilot actually wants the wheel.
- LKAS released in reverse, under 3 mph, and in a slow parking turn (under 8 mph and more than 45 degrees of steering).
- The Jeep LKAS icon follows the beta colors: commanding vs relaxed.

The 1.0 driving model is unchanged. Autospeed stays on. This does not port brake-hold, auto-follow, or ACC eco.
