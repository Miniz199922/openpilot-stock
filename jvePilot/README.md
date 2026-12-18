# jvePilot on 1.0

openpilot 1.0 for Chrysler. The driving model is stock. A White Panda works with this code.

Install: see [APPLY.md](APPLY.md).

## White Panda

Every Chrysler steering message sets two bits.

- One bit says a White Panda is in use.
- The other is on only while openpilot is actually steering. That is what tells the panda to let the wheel move under 39 mph.

Jeep Grand Cherokee (2016-18 and 2019-21): the software speed floor is off, with or without a White Panda. openpilot will command the wheel at any speed. Without a White Panda, the Jeep's own steering rack can still ignore that command below its limit. The panda is what makes low-speed steering happen.

Pacifica and Ram: the software floor stays about 39 mph unless the White Panda shows up as `0x4FF`, or `jvePilot.settings.steer.noMinimum` is set.

## What you get

- Stock 1.0 lane keeping. This is the known-good steering behavior.
- Stock ACC. This release does not turn on vision longitudinal.
- ACC can turn itself on at start.
- The wheel stays light in park, reverse, and a slow parking turn.
- A red blind-spot band beside the green path, the same length as the green path, when the car reports a car there. It does not cover the green path.
- On a Jeep, the speed on screen is matched to the dash. When the wheel speed said 33, the dash said 35, so the screen shows 35.

## Developer switches

Settings, Developer. All of these start off.

| Switch | Cars | What it does |
| --- | --- | --- |
| Brake hold (Jeep and Pacifica) | Grand Cherokee, Pacifica | After ACC has stopped the car, keeps the brake until you press the gas, the brake, or cancel. |
| 5 mph cruise step | Jeep, Pacifica, Ram | A tap of set + or set - is 5 mph. Hold the button and it stays 1 mph. |
| Test blind spot lines | any | Draws both red bands with no car beside you. Turn it off when you are done looking. |

Restart once after updating if you turn on brake hold or the 5 mph step. The panda has to allow those messages. Steering does not change when the switches are off.
