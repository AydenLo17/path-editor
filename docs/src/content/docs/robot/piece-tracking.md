---
title: Tracking game pieces
description: Turn a camera's detections into steady positions on the field, one per piece. Robot code you own and tune.
sidebar:
  order: 2
---

A detector gives a list of boxes in each photo. Used raw, pieces flicker in and out, swap places in the list,
and jump about in range. The piece filter keeps one steady position per piece, so whatever uses them (the
[intake assist](/robot/intake-assist/), or a drive to a piece) has something stable to aim at.

This is **robot code, not part of the library**. Its numbers depend on your camera and your game piece.

## The approach

1. **Keep pieces in the wheel-odometry frame**, as the [tag filter](/robot/tag-alignment/) keeps its tag. A
   piece then stays put on the floor while the robot drives, and a vision correction cannot move it.
2. **Know which piece is which.** A detection close to a piece already known is that piece, seen again.
3. **A camera measures angles, not distance.** Looking down at the floor from a low height, a small error in
   the angle is a small error to the side and a large error in range. At 2 m it is about ten times larger in
   range. So each sighting is trusted a lot to the side and little in range, until the robot is close.
4. **One stray detection is not a piece.** A piece counts once it has been seen twice, and is forgotten when
   it has not been seen for half a second.

## The code

Two classes in `frc.robot.subsystems.vision`:

| Class | Job |
| --- | --- |
| [`PieceTracker`](https://github.com/Hemlock5712/Precision-Drive/blob/library-drive/src/main/java/frc/robot/subsystems/vision/PieceTracker.java) | Reads the camera, turns each detection's two angles into a spot on the floor (`CameraRay`), and hands every photo over. |
| [`PieceFilter`](https://github.com/Hemlock5712/Precision-Drive/blob/library-drive/src/main/java/frc/robot/subsystems/vision/PieceFilter.java) | The maths: matching, weighing and forgetting. |

### How wrong one sighting can be

An angle error `e` moves the spot `e × range` to the side. Along the line of sight the ray meets the floor at a
shallow angle, so the same error moves it much further.

```java
double side = angleNoiseRadians * range;
double along = angleNoiseRadians * (range * range + dropMeters * dropMeters) / dropMeters;
```

`dropMeters` is how far the lens is above the pieces' centers. A higher camera is a steeper ray and a better
range.

### Is this a piece I already have?

```java
boolean close = across < Math.max(SAME_PIECE_METERS, 3.0 * acrossNoise)
    && alongSight < SAME_RANGE_METERS;
```

To the side the camera is sharp, so the allowance is small. In range it is not only noisy but often wrong the
same way photo after photo (a piece height or a camera tilt slightly off), which no averaging shows. So range
gets a fixed, generous allowance, and the nearer sighting then corrects the estimate.

### Blend it in

A matched detection updates that piece with a two-dimensional Kalman update: the same "move by how unsure I am
over how unsure plus how noisy" as the tag filter, with the noise stretched along the line of sight. A
detection that matches nothing starts a new piece.

### Hand the pieces out

```java
if (t.sightings >= SIGHTINGS_TO_COUNT) {
  out.add(new Translation2d(t.x, t.y));
}
```

`fieldPieces(odometryNow, fieldNow, now)` then places each on the field pose, measured from where the robot is
now in odometry.

:::caution
Hand over **every** photo, an empty one too. An empty photo is how the filter learns a piece has gone.
:::

## The numbers

Constants at the top of `PieceFilter`, plus the camera's position in `PieceTracker`. None has been set on a
real robot.

| Number | Starts at | Raise it and | Lower it and |
| --- | --- | --- | --- |
| `MEMORY_SECONDS` | 0.5 s | A piece survives a longer dropout, and a picked-up piece lingers | Pieces flicker when the detector misses a frame |
| `SIGHTINGS_TO_COUNT` | 2 | Fewer false pieces, later first sight | A single false detection becomes a piece |
| `SAME_PIECE_METERS` | 0.15 m | Two pieces side by side merge into one | One piece splits into two |
| `SAME_RANGE_METERS` | 0.5 m | Two pieces in a line merge | A far piece splits as the robot closes in |
| `DRIFT_METERS` | 0.004 m | Follows a nudged piece sooner | Steadier, slower to notice a piece has moved |
| angle noise (constructor) | 0.3° | Steadier, slower | Follows each photo more closely |

Get the camera's height and tilt in `PieceTracker` right before touching any of these. A tilt one degree off
puts every piece the same distance too near or too far, and no filter number fixes that.

## What to log

`PieceTracker` publishes under `PieceTracker/`.

| Entry | What it tells you |
| --- | --- |
| `Pieces` | How many pieces count |
| `Tracks` | How many are being tracked, those seen only once too |
| `FieldPieces` | Where they are, to draw on the field view |

Reading a log:

- **`Tracks` is often above `Pieces`.** The detector is producing one-off false detections. Raise its
  confidence threshold before raising `SIGHTINGS_TO_COUNT`.
- **One piece on the floor, two in `FieldPieces`.** The piece is splitting: check the camera's height and tilt,
  then raise `SAME_RANGE_METERS`.
- **A piece slides toward the robot as it closes in.** Expected: the near sighting is correcting the far one.
  If it slides a long way, the tilt or the piece height is off.

## What it does not do

- **It does not detect anything.** The camera's pipeline does.
- **It does not tell kinds of piece apart.** Run one filter per kind.
- **A piece has no identity your code can read.** To stay with one, compare positions, as the intake assist does.

## More

- [Intake assist](/robot/intake-assist/): what uses these pieces.
- [Aligning on a tag](/robot/tag-alignment/): the same filter for one object.
