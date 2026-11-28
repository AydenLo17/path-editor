---
title: The output limiter
description: The one limit every velocity command passes through, for paths and for teleop.
sidebar:
  order: 8
---

The follower's laws say what velocity they want, not whether the robot can get there in one loop. The **output
limiter** returns the largest step toward the wanted velocity that the robot can take without slipping.

Every output of [`PathFollower`](/reference/follow/pathfollower/), the rail and the intake assist goes through
an [`OutputLimiter`](/reference/follow/outputlimiter/). The driver's sticks reach it through
[`DriveLimiter`](/reference/wpilib/drivelimiter/).

## What it does

1. It keeps the last commanded `vx`, `vy` and spin rate. It is reset to the measured velocity once, when a
   command starts.
2. Each loop it works out the acceleration needed to reach the wanted velocity.
3. **Spin.** It clamps the spin acceleration to the spin acceleration cap.
4. **Motors.** When the step speeds the robot up, it cuts the part along the direction of travel to what the
   drive motors can add at the fastest wheel's speed.
5. **Grip.** Translation and spin share one budget. Over the budget, it multiplies all three parts by the same
   factor, so the step keeps its direction.
6. It adds what is left to the command.

```text
|a| + c·|α| ≤ budget
```

`a` is the acceleration, `α` the spin acceleration, and `c` the **spin lever**, a length.

Every velocity given to one limiter must be in the same frame, the field's or the driver's.

## The numbers

The traction limit `A` is covered in [Traction](/concepts/traction/).

| Name | Value | Unit | What it is |
| --- | --- | --- | --- |
| Spin acceleration cap | `maxAngularRadPerSecSquared`, or 720 | °/s² | From the robot file, or the default |
| `tractionShare` | 0.9 | | The plan keeps a 10 % margin |
| `A`, default robot | 12.8 | m/s² | `tractionMetersPerSecondSquared()` |
| Spin lever `c`, default robot | about 0.24 | m | From moment of inertia `I`, mass `m` and module radius `r` |
| Budget in the follower | `A / tractionShare` | m/s² | The plan stays under `A`, and the corrections spend the margin |
| Budget in teleop, the rail and the intake assist | `A` | m/s² | No plan underneath, so the margin is kept |
| Motor push | | | The robot file's motor, gear ratio, wheel radius, stator current limit and mass |

The limiter has no settings of its own. To change what it allows, change
[the robot file](/files/robot-file/).

:::note
`acceleration()` reports the step the limiter just took. Teleop turns that into wheel forces, and a path uses
the plan's acceleration instead. See [Feed-forward](/concepts/feed-forward/).
:::

## What it does not do

- **It does not cap speed.** A wanted velocity above top speed is passed on. The motor stage only stops the
  command speeding up further.
- **It does not detect slip.** On a floor with less grip than the robot file says, the wheels slide.
- **It does not know where each module is.** Sharing the push between wheels is the job of
  [`WheelForces`](/reference/follow/wheelforces/).

## More

- [The teleop limiter](/guides/teleop-limiter/): the robot code.
- [`OutputLimiter`](/reference/follow/outputlimiter/)
- [`DriveLimiter`](/reference/wpilib/drivelimiter/)
