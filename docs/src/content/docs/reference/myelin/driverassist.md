---
title: DriverAssist
description: Teleop driving at the paths' limits, plain, held to a rail, or nudged onto a game piece.
sidebar:
  order: 3
---

`DriverAssist` takes the velocity the driver's sticks ask for, limits it to what the robot can reach this loop without spinning its wheels or tipping, and sends it to the drivetrain.

You meet it when you write a teleop drive command, a "hold this line" button or an intake-assist button. The guides are [The teleop limiter](/guides/teleop-limiter/), [Rails](/guides/rails/) and [Intake assist](/guides/intake-assist/).

## Example

```java
// In the command's constructor: one DriverAssist per command
DriverAssist assist = myelin.driverAssist();

// When the command starts
assist.reset();

// Every loop, one of these. fromTheSticks is the field-relative velocity your code worked out
// from the joysticks, in the frame the robot's pose is in. Each call sends the command itself.
assist.drive(fromTheSticks);                                      // plain teleop
assist.driveOnRail(trench, fromTheSticks, 4.0);                   // held to a Rail, 4.0 m/s top speed
assist.driveTowardPiece(onField, robotToIntake, fromTheSticks);   // nudged onto a game piece
```

## Making one

| Method | What it does |
| --- | --- |
| `myelin.driverAssist()` | The only way to make one. It has no public constructor. It keeps the follower settings in use at that moment, so call `withSettings` first. |

## Methods

| Method | Returns | What it does |
| --- | --- | --- |
| `reset()` | nothing | Starts from the robot's measured velocity, so a robot already moving is not asked to stop in one loop. Reads the alliance, for [`Rail`](/reference/myelin/rail/)s written for blue, and the clock. Forgets the piece it was chasing. Call it when the command starts. |
| `drive(ChassisVelocities sticks)` | `ChassisVelocities` | One loop of plain teleop: sends the closest velocity to `sticks` the robot can reach this loop, and returns what it sent. |
| `driveOnRail(Rail rail, ChassisVelocities sticks, double maxSpeed)` | `ChassisVelocities` | One loop held to `rail`: the robot is pulled onto the line, and to the rail's heading if it has one, and the part of `sticks` along the line drives it. Returns the velocity it sent. |
| `driveTowardPiece(List<Translation2d> pieces, Transform2d robotToIntake, ChassisVelocities sticks)` | `ChassisVelocities` | One loop of intake assist: the driver's velocity, turned a little to line the intake up on the piece they are heading for. The driver keeps their speed and their turning. Returns the velocity it sent. |
| `driveTowardPiece(List<Translation2d> pieces, Transform2d robotToIntake, ChassisVelocities sticks, double eagerness)` | `ChassisVelocities` | The same, with your own eagerness. |
| `chosenPiece()` | `Optional<Translation2d>` | The piece the last `driveTowardPiece` was nudging toward, or empty. For an indicator or a log. |
| `wanted()` | `ChassisVelocities` | What the rail or the nudge wanted on the last loop, before the limiter. For logging. |
| `lastCommand()` | `ChassisVelocities` | The velocity sent on the last loop. Zero before the first loop. |

### Arguments

| Argument | Unit | Meaning |
| --- | --- | --- |
| `sticks` | m/s, rad/s | The driver's velocity, field-relative, in the frame the robot's pose is in. It is not turned for red. |
| `rail` | | The line to hold, a [`Rail`](/reference/myelin/rail/). Written for blue and turned for red, unless it is `asWritten()`. |
| `maxSpeed` | m/s | The robot's top speed at full stick. |
| `pieces` | m | The game pieces in view, as positions on the field in the frame the robot's pose is in. [`PieceMap.fieldPieces`](/reference/myelin/piecemap/) produces this list. |
| `robotToIntake` | m | Where the intake's mouth is on the robot. |
| `eagerness` | none | How hard the nudge turns the driver toward the piece. The default is 1.5. At 1 the intake lines up only as it arrives. More lines it up sooner and turns the robot's travel further. |

## What each call reads and sends

| Thing | Where it comes from |
| --- | --- |
| The pose and velocity | The suppliers given to `Myelin.load`. The velocity is read at `reset()`, the pose every loop. |
| The loop time | The library's clock, `Timer.getTimestamp()` unless `withClock` is set. It is held between 0.001 s and 0.1 s. |
| The alliance | Read at `reset()`. |
| The output | The `fieldOutput` given to `Myelin.load`, or the [`WheelForceDrive`](/reference/myelin/wheelforcedrive/) with each wheel's force once `withWheelForces` is set. |
| The forces from `drive` | The limiter's own step this loop. |
| The forces from `driveOnRail` and `driveTowardPiece` | The plan's part of the step, held to the traction limit. |

## Good to know

- **Everything is in the frame the robot's pose is in**: the sticks, the pieces and the velocity returned. `withCornerOrigin` changes nothing here.
- **Only a `Rail` is turned for red.** It is turned the first time it is used after `reset()`.
- **Make each `Rail` once and keep it.** The assist works out a rail's line the first time it sees that object, so a new `Rail` every loop repeats the work.
- **Settings are picked up at `reset()`.** A `myelin.withSettings` call made after the assist was created applies from its next reset.
- **A first call without `reset()` resets first.**
- **Releasing the button is the way off a rail.** A stick pushed straight across the rail does not move a robot that is on it.
- **With no piece chosen**, `driveTowardPiece` sends the driver's velocity through the limiter, the same as plain teleop.
- **It does not detect slip.** On a floor with less grip than the robot file says, lower the grip in the robot file. See [Traction](/concepts/traction/).

:::caution
How hard a rail pulls and how eager the intake assist is are feel numbers. Nothing in the library measures what a driver prefers, and neither assist has run on a real robot. Try them with a driver, at low speed first.
:::

## More

- [The output limiter](/concepts/output-limiter/), [The rail law](/concepts/rail-law/) and [Piece assist](/concepts/piece-assist/): the rules behind each call.
- [`RailFollower`](/reference/follow/railfollower/), [`RailLaw`](/reference/follow/raillaw/) and [`PieceAssist`](/reference/follow/pieceassist/): the classes that do the math, and their numbers.
- [The drivetrain](/start/drivetrain/): `getPose`, `getFieldVelocity` and `driveFieldVelocity` belong to your own drivetrain.
