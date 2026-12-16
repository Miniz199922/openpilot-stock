# jvePilot on 1.0

Jeep / White Panda behavior on an otherwise stock openpilot 1.0 tree.

`launch_chffrplus.sh` copies `jvePilot/overlay` onto the opendbc submodule before openpilot builds. That is what makes ACC On, the White Panda bits, and the parking relax actually run. Files that only sit in `jvePilot/` do nothing.

See APPLY.md for the install link.
