# Proposal: a smaller Myelin API

**Approved by Joe on 2026-11-28 ("Approve all") and built.** `lib/MIGRATION.md` is the list of what changed;
this file is kept as the record of what was proposed. Where the result differs from the text below:

- `driveTowardPiece` has no `maxSpeed` argument: the old `towardPiece` took one and never used it.
- `continuingFrom(previous)` is gone too, which the proposal did not mention: a path that ends still moving
  hands its command to the next one by itself.
- `PathCommand` has `follower()` and `onTheFly()`, and `Myelin` a few read-only getters (`pathNames()`,
  `eventNames()`, `pointNames()`, `point(...)`, `settings()`, `pathfinder()`, `loadMillis()`): the end-to-end
  suite lives in another package and needed them, and they are the escape hatch.
- `Rail` has `withEnds(start, end)` where Precision-Drive's had a second `between`, `asWritten()` for a rail
  that should not be turned for red, and getters.
- `withSettings` takes a lambda on the settings builder; `withAlliance` takes "is it red".
- Public surface as built, counted from the source: 10 public classes and 75 public methods and constructors,
  overloads included (it was 15 classes, 113 methods and constructors, and 11 public constants). The estimate
  below of "about 95 to about 35" was low on both sides: every name-taking method has a String twin, and the
  getters above were added. The four calls a student learns first are as proposed.
- Choice 1 was checked as promised: plain driving through `DriverAssist` matches `OutputLimiter` bit for bit,
  velocity and wheel forces (`DriverAssistTest`), so `DriveLimiter` was removed.

The comparison against PathPlanner's `new-path` branch is in `bench/RESULTS.md`.

---

For Joe to approve or adjust. Nothing has been changed yet. About five minutes to read.

## What the audit found

The maths is fine and stays as it is. The problem is the layer a student touches (`frc.team5712.path.wpilib`):
15 public classes and about 95 public methods, of which Precision-Drive uses 6 classes and 22 methods.

| Finding | Detail |
|---|---|
| Setup is repeated | The drivetrain is passed to every command (`otf.to(drive, ...)`), after `Pathfinding` was already given its pose, velocity and output. Every teleop helper needs robot code to work out `dt`, pass the module positions and fetch the wheel forces. |
| Robot code converts frames | `CenterFrame.convert` appears 9 times in Precision-Drive, around every pose, velocity and force that crosses into a path command. The rail, intake assist and limiter are *not* converted, so one robot has two frames. |
| Two ways to do one thing | Two goal filters (`TagGoal`, and the averaged `withMovingGoal(goal, seconds)`). Two ways to build a follow command (`otf.follow`, and a seven-argument constructor). Two ways to bind an event (`paths.bindEvent`, `command.onEvent`). `withTolerance` and `setTolerance`. |
| Two command classes | `FollowPathCommand` and `PathfindCommand` each have `withMovingGoal`, `finishWhen`, `withClock`, `withFrame`; only one has `withTolerance`. A student has to know which they are holding. |
| Names that mislead | `Pathfinding` (variable `otf`) also builds plain follow commands. `toTarget` against `to` hides the real difference (flipped on red or not). `RailDrive` also does the intake assist. `thenFollow` drives *to* the path first. |
| Core types leak | Robot code imports from three packages: `wpilib`, `core` (`RobotConfig`, `FieldFrame`) and `follow` (`FollowerConfig`, `Rail`). Precision-Drive keeps its own 117-line `Rail` only to convert WPILib types and flip for red. |
| `PathLibrary` exposes its insides | 12 public constants and getters nobody outside tests calls (`loadField`, `pathfinder(String)`, `widePathfinder`, `warmUpMillis`, `SUFFIX`, ...). |
| Used by nobody | Averaged goal (bench and one test only). `RailDrive.choosePiece`, `RailDrive.rail`, `PathfindCommand.replan`, `currentGoal`, `onTheFly`, `PathLibrary.requireNames` by hand, the `FollowPathCommand` constructor (tests only). |

PathPlanner, for scale: one `AutoBuilder.configure(...)` call, then `followPath`, `pathfindToPose`,
`pathfindThenFollowPath` and `NamedCommands.registerCommand`. Five entry points. Its flexibility is a few
optional arguments and one interface you can swap.

## The proposed API

One package to import, `frc.team5712.myelin`. One object, built once.

```java
// In the drivetrain, once
Myelin myelin = Myelin.load(this, this::getPose, this::getFieldVelocity, this::driveFieldVelocity);

// The four things a student learns first
myelin.follow(Paths.TO_REEF)                      // a drawn path
myelin.driveTo(new Pose2d(2, 1, Rotation2d.kZero)) // to a pose, round the obstacles (written for blue)
myelin.driveToThenFollow(Paths.TO_REEF)            // to a path's start, then the path
myelin.on(Events.INTAKE_DOWN, intake.lower())      // an event drawn in the editor runs a command
```

Every one of the first three returns the same type, `PathCommand`, with the same four options:

```java
.withMovingGoal(supplier)      // the end follows a goal seen by a camera
.finishWhen(condition)         // hold the goal until this is true
.withTolerance(meters, angle)  // what "finished" means
.withFootprint(supplier)       // plan with a mechanism out
```

### Today against proposed

| Today | Proposed | Why |
|---|---|---|
| `PathLibrary.loadAll()` + `new Pathfinding(paths, config, pose, velocity, output, redFrame)` | `Myelin.load(drive, pose, velocity, output)` | One object. Half-turn flip and default settings unless told otherwise. |
| `otf.follow(drive, Paths.X)` | `myelin.follow(Paths.X)` | The drivetrain is known. |
| `otf.to(drive, pose)`, `otf.toPoint(drive, Points.X, heading)` | `myelin.driveTo(pose)`, `myelin.driveTo(Points.X, heading)` | |
| `otf.toTarget(drive, supplier)` | `myelin.driveToMeasured(supplier)` | Says what differs: a pose you measured, used as given, not flipped. |
| `otf.thenFollow(drive, Paths.X)` | `myelin.driveToThenFollow(Paths.X)` | |
| `paths.bindEvent(e, cmd)`, `command.onEvent(e, cmd)`, `command.withEvents(paths)` | `myelin.on(e, cmd)` | One way. Always applied. |
| `FollowPathCommand`, `PathfindCommand` | `PathCommand` | One type, one set of options. |
| `withTolerance` / `setTolerance` | `withTolerance` | |
| `withMovingGoal(goal, seconds)`, `PathFollower.bindGoal(goal, seconds)` | removed | `TagGoal` is the filter. Already agreed. |
| `new FollowPathCommand(name, drive, follower, pose, velocity, output, redFrame)` | removed from the public API | `myelin.follow` is the way. |
| `new Pathfinding(...).withWheelForces(modules, drive3)` | `Myelin.load(...).withWheelForces(modules, drive3)` | Same, moved. |
| `FollowerConfig.defaults(robot).toBuilder().easeInPerSecond(8).build()` | `.withSettings(s -> s.easeInPerSecond(8))` | No core imports. |
| `FieldFrame.RED_HALF_TURN` argument | default; `.withMirroredField()` for a mirrored year | |
| `CenterFrame.convert(...)` in robot code | `.withCornerOrigin(length, width)` | The library converts. Delete the line when WPILib moves the origin. |
| `DriveLimiter` (reset, limit, wheelForces) and `RailDrive` (reset, onRail, towardPiece, wheelForces, wanted, chosenPiece, choosePiece, rail) | `DriverAssist` from `myelin.driverAssist()`: `reset()`, `drive(sticks)`, `driveOnRail(rail, sticks, maxSpeed)`, `driveTowardPiece(pieces, robotToIntake, sticks, maxSpeed)` | It reads the pose and the clock, limits, works out the wheel forces and sends them. Same laws, same numbers. |
| `follow.Rail` (doubles) + Precision-Drive's own `Rail` (WPILib types, alliance flip) | `Rail` with WPILib types: `Rail.through`, `Rail.between`, `withHeading`, `withPullIn`, flipped for red by the library | The robot's copy goes. |
| `TagGoal`, `PieceMap` | unchanged | Used, small, and nothing else does their job. |
| `PathLibrary`'s `loadField`, `pathfinder(...)`, `widePathfinder(...)`, timings, constants | not public | Tests reach them inside the package. |
| `PathId`, `EventId`, `PointId`, generated `PathEditorNames` | unchanged (new package in the generated import) | |
| `Conversions`, `PathTelemetry`, `DriveOutput` | not public | Internal. Telemetry keys do not change, so the editor's live view is untouched. |
| packages `core`, `follow`, `plan`, `sim` | unchanged | The maths, the bench and the TypeScript port see no difference. |

Public surface a student can see: **15 classes and about 95 methods become 9 classes and about 35 methods**
(`Myelin`, `PathCommand`, `DriverAssist`, `Rail`, `TagGoal`, `PieceMap`, `WheelForceDrive`, and the three
name interfaces counted as one idea).

### What stays as an escape hatch

- `myelin.path(Paths.X)` gives the built `Path`, and `myelin.robot()` the robot's numbers.
- `core`, `follow` and `plan` stay public and WPILib-free: `PathFollower`, `OnTheFly`, `OutputLimiter`,
  `RailLaw`, `PieceAssist`, `TagFilter`. A team that wants its own command writes one against these, as the
  bench does. This is PathPlanner's "build the command by hand" route.
- String names still work everywhere a generated name does, for a team without the editor's generated file.
- `withSettings`, `withClock`, `withAlliance` on `Myelin` for tuning and tests.

## What it does to Precision-Drive

Setup, in `DriveMechanism`:

```java
// before
public final PathLibrary paths = PathLibrary.loadAll();
pathfinding = new Pathfinding(paths, DriveTuning.follower(paths.robot()),
        () -> CenterFrame.convert(getPose()),
        () -> CenterFrame.convert(getFieldVelocity()),
        velocity -> driveFieldVelocity(CenterFrame.convert(velocity)),
        FieldFrame.RED_HALF_TURN)
    .withWheelForces(getModuleLocations(), (velocity, forcesX, forcesY) ->
        driveFieldVelocity(CenterFrame.convert(velocity),
            CenterFrame.convert(forcesX), CenterFrame.convert(forcesY)));

// after
public final Myelin myelin =
    Myelin.load(this, this::getPose, this::getFieldVelocity, this::driveFieldVelocity)
        .withCornerOrigin(AllianceFlip.fieldLength(), AllianceFlip.fieldWidth())
        .withWheelForces(getModuleLocations(), this::driveFieldVelocity)
        .withSettings(s -> s.easeInPerSecond(DriveTuning.EASE_IN));
```

Drive to a tag:

```java
// before
drivetrain.pathfinding()
    .toTarget(drivetrain, () -> CenterFrame.convert(mapGoal))
    .withMovingGoal(() -> { tracker.update(); return tracker.getFieldGoal().map(CenterFrame::convert); })
    .finishWhen(tracker::hasLock);
drive.setTolerance(0.02, Rotation2d.fromDegrees(2.0));

// after
drivetrain.myelin.driveToMeasured(() -> mapGoal)
    .withMovingGoal(() -> { tracker.update(); return tracker.getFieldGoal(); })
    .finishWhen(tracker::hasLock)
    .withTolerance(0.02, Rotation2d.fromDegrees(2.0));
```

The rail, every loop (the same shape replaces `TeleopDrive`'s and `IntakeAssist`'s loop bodies):

```java
// before
double now = Utils.getCurrentTimeSeconds();
double dt = Math.clamp(now - lastTime, 0.001, 0.1);
lastTime = now;
Pose2d pose = drivetrain.getPose();
ChassisVelocities commanded = assist.onRail(rail.line(), pose, driver, maxSpeed, dt);
double[][] forces = assist.wheelForces(drivetrain.getModuleLocations(), pose.getRotation());
drivetrain.driveFieldVelocity(commanded, forces[0], forces[1]);

// after
ChassisVelocities commanded = assist.driveOnRail(rail, driver, maxSpeed);
```

Files that go: `utils/CenterFrame.java` (55 lines), `utils/Rail.java` (117 lines). `DriveToPose` and
`DriveToTag` could become one-line factory methods, but that is Joe's call in his own repo.

## Trade-offs, and where there is a choice

1. **One `DriverAssist` for plain teleop, the rail and the intake assist** (recommended), or three classes.
   One, because they share the limiter's memory: switching from the rail back to the sticks carries on from
   the last command. Plain driving through it is the same `OutputLimiter.limit` call `DriveLimiter` makes
   today; I will check the numbers match to the last bit before removing `DriveLimiter`, and keep it if they
   do not.
2. **`DriverAssist` reads the clock and sends the command itself** (recommended), or returns a velocity as
   today. Sending removes six lines per command and the chance of forgetting the forces. The cost: robot code
   that wants to alter the command before sending cannot. `assist.lastCommand()` stays for logging.
   The `dt` guard (0.001 to 0.1 s) moves into the library with the same bounds.
3. **The library owns the corner-origin conversion** (recommended). The cost is a setting that will be deleted
   in a later WPILib; the gain is one frame in robot code now. The rail and pieces today are frame-blind, so
   they keep working in the robot's frame unchanged.
4. **Rename the package to `frc.team5712.myelin`** (recommended, but the least important). It makes every
   docs page and the editor's generated import change. If you would rather not, everything else above works
   in `frc.team5712.path.wpilib`.
5. **Wrapper pairs stay** (`TagGoal` over `TagFilter`, `PieceMap` over `PieceFilter`, `DriverAssist` over
   `RailFollower`). The bench and the TypeScript port need the maths without WPILib, so the split is real.
   What changes is that a student never has to import the lower half.
6. **String names stay** next to the generated ones. Removing them would make the editor compulsory.
7. **`sim` ships in the robot's jar today** (`FollowerSim`, `SimDrivetrain`). I would leave it: the e2e tests
   and tools use it, and it is small. Say if you want it out.

Not changed by any of this: how the rail, the intake assist and the teleop limiter behave, their constants,
the path maths, the fixtures, the file formats, and the telemetry keys.

## If approved, the work

`lib/src/wpilib` rewritten to the above; the averaged goal removed from `PathFollower`, `OnTheFly`,
`BenchServer` and `bench/followers/ours_v2.py`; tests, `DocScenes` and the e2e suite moved to the new API; the
editor's generated `PathEditorNames` import updated; `lib/README.md`, `TODO.md`, `lib/MIGRATION.md` (every old
name to its new one) and a patch for Precision-Drive written. No docs pages touched, nothing published or
pushed.

**Last step, once the rewrite passes its tests: compare against PathPlannerLib** (your request, relayed
2026-11-28). The bench's matched courses and seeds are run again on the rewritten library and on PathPlanner's
`new-path` branch, reporting accuracy (end error, cross-track error, settling) and speed (time against the
plan, and compute time per step and per plan where the bench measures it), with what was simulated stated.
I have not yet checked which PathPlanner version the bench runs today; if it is not `new-path` I will say what
benching that branch takes, and ask before downloading anything.
