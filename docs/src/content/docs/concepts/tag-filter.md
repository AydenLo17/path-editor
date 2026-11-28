---
title: The tag filter
description: How camera sightings of one AprilTag become a steady goal that pose corrections cannot move.
sidebar:
  order: 15
---

A real field is built by hand, so a scoring element can sit a few centimeters from where the field map says.
[`TagFilter`](/reference/follow/tagfilter/) measures the goal from the tag itself: it filters the camera's
sightings of one tag into a steady pose to drive to.

Robot code uses it through [`TagGoal`](/reference/wpilib/taggoal/).

## What it does

| Pose | Comes from | Behavior |
| --- | --- | --- |
| Wheel-odometry pose | The wheels and the gyro alone | Drifts slowly, never jumps |
| Field pose | Odometry corrected by vision | Right on average, moves a centimeter or two per correction |

The follower drives with the field pose. The filter stores the tag in the **odometry frame**, so a vision
correction moves the robot and the goal together.

1. Robot code hands over each sighting: the tag as seen from the robot, and the odometry pose at capture.
2. It skips a sighting from farther than `MAX_DISTANCE_METERS`.
3. It places the tag in the odometry frame, and sets the sighting's noise from the distance to the tag.
4. A sighting more than `JUMP_METERS` from the estimate is a **jump**. The first and second in a row are
   skipped. A third restarts the estimate from that sighting.
5. It updates x, y and yaw, each with its own small **Kalman filter**. That is a weighted average that trusts
   each sighting by how good it is.
6. It is **locked** once `SIGHTINGS_TO_LOCK` sightings agree. Until then `fieldGoal` returns empty and the
   follower keeps the goal it had.

- **Lock does not expire.** Odometry carries the estimate while the tag is out of view.
- **Bind it with the plain moving goal**, not the averaging form. See [Moving goals](/concepts/moving-goals/).

:::caution
`reset()` forgets the estimate. Call it when a new approach starts, or the follower gets a goal from the last
approach's tag.
:::

## The numbers

| Constant | Value | Meaning |
| --- | --- | --- |
| `MAX_DISTANCE_METERS` | 3.5 m | Sightings from farther than this are skipped. |
| `JUMP_METERS` | 0.25 m | A sighting this far from the estimate is a jump. |
| `JUMPS_TO_RESTART` | 3 | This many jumps in a row restart the estimate. |
| `SIGHTINGS_TO_LOCK` | 3 | Locked once this many sightings agree. |
| `XY_NOISE_FLOOR` | 0.005 m | Position noise at zero distance. |
| `XY_NOISE_PER_M2` | 0.01 m per m² | Position noise added per meter squared of distance. |
| `YAW_NOISE_FLOOR` | 0.5° | Yaw noise at zero distance. |
| `YAW_NOISE_PER_M` | 1.5° per meter | Yaw noise added per meter of distance. |
| `XY_DRIFT` | 0.002 m | Position uncertainty added before each sighting. |
| `YAW_DRIFT` | 0.1° | Yaw uncertainty added before each sighting. |

The first four are public. The noise and drift numbers are private, and model a typical camera.

## What it does not do

- **It does not read a camera or decode tags.**
- **It tracks one tag.** Use one filter per tag.
- **It does not correct the robot's pose** or check the sighting against the field map.

:::note
The library has not run on a real robot, so the noise model has not been compared with a real camera.
:::

## More

- [Goals from a camera](/guides/moving-goals/#align-on-a-tag): the robot code.
- [`TagFilter`](/reference/follow/tagfilter/)
- [`TagGoal`](/reference/wpilib/taggoal/)
