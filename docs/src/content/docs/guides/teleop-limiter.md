---
title: Teleop limiter
description: Limit the driver's sticks with the same traction numbers the paths use.
sidebar:
  order: 9
---

`DriverAssist` takes the velocity the driver wants and sends the drivetrain the closest one the robot can reach
this loop without slipping or tipping. It reads the same `robot.json` the paths do.

## Limit the sticks

```java
DriverAssist assist = myelin.driverAssist();   // one per command, made in its constructor

// When the drive command starts. It begins from how the robot is moving now:
// after a path it may be rolling, and starting from zero would ask it to stop in one loop.
assist.reset();

// Every loop. This sends the command to the drivetrain and returns what it sent, for a log.
ChassisVelocities sent = assist.drive(wanted);
```

## Turn the sticks into field directions

The sticks are in the driver's directions: forward is away from their alliance wall.

```java
Translation2d fieldDirection =
    new Translation2d(speed * Math.cos(direction), speed * Math.sin(direction))
        .rotateBy(drive.getOperatorForwardDirection());   // 0° on blue, 180° on red

ChassisVelocities wanted =
    new ChassisVelocities(fieldDirection.getX(), fieldDirection.getY(), turn * maxAngularRate);
```

## Good to know

- **Do not call the drivetrain yourself.** `drive` sends the velocity, and each wheel's push once
  [wheel forces](/guides/wheel-forces/) are turned on.
- **It times the loop itself**, with the library's clock, and takes a loop to be 0.001 to 0.1 seconds long.
- **The sticks are in the frame the robot's pose is in.** Field-relative, as `Myelin.load` was given it.
- **It limits three things each loop, in order:** spin acceleration, the motors' push when speeding up, then
  translation and spin together to the traction limit.
- **The spin acceleration cap** is the robot file's, or 720°/s² if the file has none.
- **The traction limit** is the one the paths are planned to: `tractionShare`, 0.9 by default, of grip or
  tipping, whichever comes first.
- **There is no slip detection.** If the wheels still spin on a full stick, lower `frictionCoefficient` to the
  floor's real value, or lower `tractionShare`. Both change the paths too.

## More

- [The output limiter](/concepts/output-limiter/) and [Traction](/concepts/traction/): where the limit comes from.
- [DriverAssist](/reference/myelin/driverassist/) and [OutputLimiter](/reference/follow/outputlimiter/): every method.
- [Robot file](/files/robot-file/): the numbers it reads.
