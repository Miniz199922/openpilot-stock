# jvePilot on 1.0

openpilot 1.0 for Chrysler and Jeep. It runs on a comma 3X and a comma four. A White Panda works with this code.

The original comma 3 cannot run this branch. Use the beta instead: [jvePilot-beta](https://github.com/Miniz199922/openpilot-jve/tree/jvePilot-beta).

Install: see [APPLY.md](APPLY.md).

This page is what the branch actually does. Longitudinal control is not in this build. Speed is the car's own ACC.

## Cars

- Jeep Grand Cherokee, 2016–18 and 2019–21
- Chrysler Pacifica, 2017–23, and Pacifica Hybrid, 2017–24
- Ram, with the speed floor below

## Steering

The Grand Cherokee is the car that was driven.

- In town it uses slower torque steps, so it does not overshoot a sharper turn. Highway curves stay on the 1.0 tune.
- The wheel stays light in park, reverse, neutral, with the seatbelt off, and in a slow parking turn. It is not commanding the wheel there.
- The software speed floor is off, with or without a White Panda. openpilot will command the wheel at any speed. Without a White Panda, the Jeep's own rack can still ignore that command below its limit. The panda is what makes low-speed steering happen.

Pacifica and Ram keep their own 1.0 torque values. Those are the same numbers the beta used for those cars, and they are not the Jeep's numbers. Their software floor stays about 39 mph unless a White Panda shows up as `0x4FF`, or `jvePilot.settings.steer.noMinimum` is set.

## White Panda

Every Chrysler steering message sets two bits.

- One bit says a White Panda is in use.
- The other is on only while openpilot is actually steering. That is what tells the panda to let the wheel move under 39 mph.

## Speed on the screen

The comma shows the wheel speed from the ABS. The dash reads about 5% higher. 40 mph on the speedometer is about 38 on the comma. Steering uses the wheel speed, not the dash number.

## Brake hold

Settings, Developer, **Brake hold (Jeep and Pacifica)**. It starts off. Off leaves stock ACC alone.

With it on, for a Grand Cherokee or a Pacifica:

- After ACC stops the car and the Jeep lets the brake go, openpilot keeps the brake. The car does not roll.
- Press the gas, the brake, or cancel, and it lets go.
- When the car in front pulls away, it presses Resume, so you do not have to press the gas.

It has been driven on a Grand Cherokee. It has not been driven on a Pacifica yet. The switch is the same one.

Restart once after you turn it on. The panda has to allow that message.

## Blind spot

A red band sits beside the green path, the same length as the green path, when the car reports a car there. It does not cover the green path.

**Test blind spot lines** draws both bands with no car beside you. Turn it off when you are done looking.

## What this build does not do

- It does not control speed with the vision model. Stock ACC does that.
- Set + and set − are the car's own 1 mph steps.

## Developer switches

Settings, Developer. All of these start off.

| Switch | Cars | What it does |
| --- | --- | --- |
| Brake hold (Jeep and Pacifica) | Grand Cherokee, Pacifica | Holds the brake after ACC lets go. Presses Resume when the car ahead pulls away. |
| Test blind spot lines | any | Draws both red bands with no car beside you. |
