---
title: The curve
description: How Myelin turns waypoints into a smooth curve and measures it in meters.
sidebar:
  order: 2
---

A path file holds a short list of waypoints. The robot needs a point for every centimeter, the direction of
travel there, and how sharply the path bends.

[QuinticSpline](/reference/core/quinticspline/) draws the curve and
[PathGeometry](/reference/core/pathgeometry/) measures it.

## What it does

1. **One piece per pair of waypoints.** Each piece is a **quintic**, a polynomial of degree five. A path with
   five waypoints has four pieces.
2. **Pick the tangents.** The **tangent** is the direction of travel through a waypoint. The editor writes it as
   `tangentDegrees`. If it is left out, the library chooses one.
3. **Scale each piece.** `tangentScale` sets how long the curve keeps to the tangent's direction. Above 1 holds
   the direction longer. Below 1 turns sooner.
4. **Match the bend.** At each waypoint both pieces get the same position, direction and **curvature** `κ`.
   Curvature is how sharply the path bends, in 1/m, and positive turns left. You do not set it.
5. **Measure in meters.** `PathGeometry` builds a table that gives `s`, the distance along the path in meters
   from the first waypoint. Everything after the curve uses `s`.
6. **Find cusps.** A **cusp** is where the curve stops and doubles back. The speed plan stops the robot at each
   one, and the editor flags them.

A robot at speed `v` needs a sideways acceleration of `v²κ`, so a jump in curvature would make the wheels slip.

**Projection** finds where the robot is on the path and returns a [Projection](/reference/core/samples/). The
search normally covers only a window around the last known `s`, so a path that crosses itself cannot make
progress jump. The result carries the **cross-track error**: the signed distance from the path, positive when
the robot is to the left.

## The numbers

| Name | Value | Unit | What it is |
| --- | --- | --- | --- |
| `tangentScale` | 1 | | The default |
| Window scan | 5 | cm | Sample spacing for projection |
| Follower's window | 0.5 | m | Either side of the last `s` |
| Whole-path scan | 10 | cm | Sample spacing |
| Near-cusp | more than 120 degrees within 4 cm | | A hairpin counted with the cusps |
| Waypoint-relative place | `1.5` | | Halfway from waypoint 1 to waypoint 2. `PathGeometry.sAtWaypoint` converts it to meters. |

:::note
Distances are table distances. They can differ from the true arc length by up to about one part in 10,000, and
every part of the library uses the same `s`.
:::

## What it does not do

- **It does not know about the robot.** Speed, grip and motors come later, in
  [The speed plan](/concepts/speed-plan/).
- **It does not avoid obstacles.** That is the [pathfinder](/concepts/pathfinder/).

## More

- [The speed plan](/concepts/speed-plan/)
- [QuinticSpline](/reference/core/quinticspline/)
- [PathGeometry](/reference/core/pathgeometry/)
