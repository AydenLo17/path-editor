---
title: Feed-forward
description: How the follower tells each wheel how hard to push, using the plan's acceleration.
sidebar:
  order: 9
---

A wheel's velocity loop only pushes harder once it sees an error. **Feed-forward** tells each wheel the force the
planned acceleration needs before any error appears. It is optional.

## What it does

1. The follower reports the acceleration the **plan** calls for, as `commandedAcceleration()`. It does not
   difference the velocity commands, because the corrections in them carry pose noise.
2. It holds that acceleration to the spin acceleration cap and the [limiter's](/concepts/output-limiter/)
   budget. The value is zero when the path is not running.
3. [`WheelForces`](/reference/follow/wheelforces/) finds the weight on each wheel, which changes as the robot
   accelerates.
4. Each wheel gets its share of the driving push, mass times acceleration.
5. Each wheel also pushes at right angles to its arm to turn the robot, and wheels farther out push harder.
6. The result is two arrays in the field frame, forces along x and along y, in newtons, one entry per module in
   the order the modules were given.

Without a path, the feed-forward comes from somewhere else.

| Mode | Feed-forward |
| --- | --- |
| Plain teleop | The limiter's own step, `OutputLimiter.acceleration()` |
| Across the [rail](/concepts/rail-law/) | The law's own braking only |
| Along the rail | The limiter's step along the rail |

In simulation, sending these forces next to the velocity took a quarter to a third off the wheel slip at the same
path times.

## The numbers

| Name | Value | Unit | What it is |
| --- | --- | --- | --- |
| `centerOfMassHeightMeters` | 0.2 | m | Height of the center of mass. With 0 the shares do not change with acceleration. |

:::caution
The library marks 0.2 m as a guess until it is measured. Measure the robot's and put it in
[the robot file](/files/robot-file/).
:::

## What it does not do

- **No friction.** The force to keep the drivetrain turning is left to the drive motors' velocity loops and
  their static gain, kS.
- **No corrections.** The push back onto the path is left to the wheels' velocity loops.
- **No off-center guess.** Module positions must be measured from the center of mass.

:::note
The library has not run on a real robot. The slip result is from the simulator.
:::

## More

- [Wheel forces](/guides/wheel-forces/): the robot-code side.
- [`PathFollower`](/reference/follow/pathfollower/): `commandedAcceleration()`.
- [`WheelForces`](/reference/follow/wheelforces/) and [`WheelForceDrive`](/reference/wpilib/wheelforcedrive/).
