# jvePilot on 1.0

openpilot 1.0 for Chrysler and Jeep.

It runs on a comma 3X and a comma four. The original comma 3 cannot run this branch. Use the beta: [jvePilot-beta](https://github.com/Miniz199922/openpilot-jve/tree/jvePilot-beta).

Install: see [APPLY.md](APPLY.md).

## What you get

- It steers for you. On a Grand Cherokee, city turns are calmer, so it does not swing wide. Highway driving feels like normal 1.0.
- The wheel stays light when you are parked, in reverse, or making a slow parking turn.
- Speed is still your car's own cruise. This build does not take over the gas and brake.
- A red line shows beside the green path when a car is in your blind spot. It is the same length as the green path and sits next to it, not on top of it. Left is the left side. Right is the right side.
- Brake hold is under Settings, Developer. It is off until you turn it on. It works on a Grand Cherokee and a Pacifica. After cruise stops the car, it keeps you stopped. It lets go if you press the gas, the brake, or cancel. When the car in front drives away, it starts going again on its own.

## White Panda

A White Panda works with this.

On a Grand Cherokee, openpilot will try to steer at any speed, even without a White Panda. The Jeep can still ignore the wheel at a crawl unless the panda is installed.

On a Pacifica or a Ram, it will not steer under about 39 mph unless a White Panda is installed.

## The speed on the screen

The comma shows the real wheel speed. The dash shows a little higher. If the dash says 40, the comma shows about 38.
