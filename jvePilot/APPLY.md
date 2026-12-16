# Apply jvePilot beta features on 1.0

After installing this branch (or official 1.0), SSH in and run:

```bash
cd /data/openpilot
# Pull helpers
git clone --depth 1 -b jvePilot-1.0 https://github.com/Miniz199922/openpilot-stock.git /tmp/jve
cp -r /tmp/jve/jvePilot .

# Add ACC_OnOff support
cp jvePilot/chryslercan_additions.py opendbc_repo/opendbc/car/chrysler/
# Then in carcontroller.py, add the auto-ACC block that calls:
# from jvePilot.chryslercan_additions import create_wheel_buttons_command
# and sends ["ACC_OnOff"] on start (see old beta wheel_button_control)

sudo reboot
```

Core auto-ACC logic from beta:
```python
if self.auto_enable_acc and self.frame < 500 and self.frame % 5 == 0:
    if not CS.out.cruiseState.available:
        buttons_to_press.append("ACC_OnOff")
```
