---
title: Heading
description: How the planned heading is built from heading modes, rotation targets and face-point zones.
sidebar:
  order: 3
---

A swerve robot can face one way while it travels another. The **heading** is the direction the robot faces, and
[HeadingProfile](/reference/core/headingprofile/) gives the planned heading at every distance `s` along the path.

## What it does

It is built at boot as part of `Path.build`. You shape it in the editor, with four inputs.

| Input in the [path file](/files/path-file/) | What it says |
| --- | --- |
| `headingMode` | What the heading does when nothing else is set: `hold` or `faceTravel` |
| `headingDegrees` on a waypoint | The robot's heading at that waypoint |
| `rotationTargets` | A heading to reach at a place on the path |
| `facePointZones` | A stretch of path where the robot faces a point on the field |

1. With no targets, the [HeadingMode](/reference/core/headingmode/) decides. **Hold**, the default, keeps the
   direction the path starts out in. **Face travel** makes the heading equal the tangent angle.
2. Each waypoint `headingDegrees` becomes a [RotationTarget](/reference/core/rotationtarget/) at that waypoint.
   With one target or more, the targets set the heading in both modes.
3. Before the first target the robot holds the first target's heading. After the last it holds the last.
4. Between two targets it turns the short way around, spread over the whole stretch.
5. Where the turn carries on the same way, the robot passes the target still turning. At the first and last
   target, and where the turn reverses or one side does not turn, the spin stops at the target.
6. Inside a [FacePointZone](/reference/core/facepointzone/) the robot faces a fixed point on the field. The zone
   eases in over the first `blendMeters` and eases out over the last.

The [speed plan](/concepts/speed-plan/) turns heading per meter into spin. `v` is the speed along the path.

```text
spin rate  ω = v * dθ/ds
```

A big turn in a short distance makes the plan drive slower. If a path crawls through a zone, lengthen the blend
or start the zone earlier.

:::caution
Two targets at the same place make the heading jump there. A hand-edited file can do this by putting a rotation
target on a waypoint that also has `headingDegrees`.
:::

## The numbers

| Name | Value | Unit | What it is |
| --- | --- | --- | --- |
| `headingMode` | `hold` | | The default mode |
| `blendMeters` | 0.5 | m | Ease in and ease out of a face-point zone. Cut to half the zone if longer. |
| Waypoint-relative place | `1.5` | | Halfway along the arc from waypoint 1 to waypoint 2 |

## What it does not do

- **It does not correct anything.** Holding the real robot to the planned heading is the job of
  [the follower](/concepts/the-follower/).
- **It does not check that the robot fits.** That is the editor's [footprint](/concepts/footprints/) checks.

## More

- [The speed plan](/concepts/speed-plan/): how spin limits and turns on the spot are planned.
- [HeadingProfile](/reference/core/headingprofile/)
- [Sample records](/reference/core/samples/): the sample type it returns.
