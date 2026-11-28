---
title: Rail
description: A line on the field the robot is held to while the driver drives along it.
sidebar:
  order: 4
---

`frc.team5712.myelin.Rail` describes a line the robot is held to, like a train on a rail: where it is, which way it runs, where it ends and which heading to hold.

You make one for a "hold this line" button and pass it to `driveOnRail` on [`DriverAssist`](/reference/myelin/driverassist/) every loop. The guide is [Rails](/guides/rails/).

## Example

```java
// Written for blue, as the robot's pose is written. The numbers are examples.
// A line through (4.0, 1.0) running along the field's x, facing that way,
// pulled on at half the driver's speed along it.
Rail trench = Rail.through(new Translation2d(4.0, 1.0), Rotation2d.ZERO)
    .withHeading(Rotation2d.ZERO)
    .withPullIn(0.5);

// A rail between two spots, ending at both
Rail platform = Rail.between(new Translation2d(2.0, 3.0), new Translation2d(5.0, 3.0));

// Every loop of the command. assist is a DriverAssist.
assist.driveOnRail(trench, fromTheSticks, 4.0);
```

## Static methods

| Method | Returns | What it does |
| --- | --- | --- |
| `through(Translation2d point, Rotation2d direction)` | `Rail` | An endless rail through `point`, in meters, running in `direction`. The heading is left to the driver. |
| `between(Translation2d from, Translation2d to)` | `Rail` | A rail through `from`, pointing at `to`, ending at both. Throws `IllegalArgumentException` with "the two spots are the same" when they are less than a nanometer apart. |

## Instance methods

A `Rail` cannot be changed. Each of these returns a new one and leaves the other values as they were.

| Method | Default without it | What it does |
| --- | --- | --- |
| `withHeading(Rotation2d newHeading)` | The driver turns. | Also holds this heading. |
| `withEnds(double newStartMeters, double newEndMeters)` | Endless from `through`. 0 and the distance between the spots from `between`. | Stops at these distances along the rail from its point, in meters, measured the way the rail runs. |
| `withPullIn(double shareOfDriverSpeed)` | As fast as the robot can. | Pulls the robot onto the line at no more than this share of the driver's speed along the rail. Throws `IllegalArgumentException` with "the pull-in share must be more than 0" when the share is 0, negative or NaN. |
| `asWritten()` | Turned for red. | This rail is where it is on either alliance, so it is not turned for red. |

## Getters

Each returns the value as written, before any turn for red.

| Method | Returns | What it gives |
| --- | --- | --- |
| `point()` | `Translation2d` | A point on the rail, in meters. |
| `direction()` | `Rotation2d` | Which way the rail runs. |
| `heading()` | `Optional<Rotation2d>` | The heading it holds. Empty when the driver turns. |
| `startMeters()` | `double` | The near end, as a distance along the rail from its point. `Double.NEGATIVE_INFINITY` for none. |
| `endMeters()` | `double` | The far end, as a distance along the rail from its point. `Double.POSITIVE_INFINITY` for none. |
| `pullIn()` | `double` | The pull-in share. `Double.POSITIVE_INFINITY` for as fast as the robot can. |

## Frames

| Case | What to write |
| --- | --- |
| The usual rail | Write it for the blue alliance, in the frame the robot's pose is in. It is turned for red when the driver assist first uses it after `reset()`. |
| A mirrored field | Call `withMirroredField()` on [`Myelin`](/reference/myelin/myelin/). The rail is then reflected for red. |
| A rail that is in the same place on either alliance | Add `asWritten()`. |
| A robot using `withCornerOrigin` | Write the rail from the blue corner, the way the robot's own pose is written. |
| The ends | Distances along the rail keep their meaning on red. The point moves and the direction turns with it. |

## Good to know

- **It is only the line.** `DriverAssist.driveOnRail` does the driving.
- **With a pull-in of 0.5**, the robot slides on at about 27° and joins the line about `how far off ÷ 0.5` farther along.
- **`between` suits measured ends.** Drive the robot to each end, read the two poses, and paste them in.
- **It wraps [`frc.team5712.path.follow.Rail`](/reference/follow/rail/)**, the record of plain numbers the follower drives.

:::caution
The pull-in share is a feel number. It has not been reviewed with a driver on a robot. Set it with a driver, at low speed first.
:::

## More

- [The rail law](/concepts/rail-law/): what each part does to the robot.
- [Alliances](/guides/alliances/): written for blue, turned for red.
