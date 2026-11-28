# Migrating to the smaller API (2026-11-28)

Every public name that was renamed or removed, old to new. For the docs site and for Precision-Drive. Nothing
about how the robot drives changed: the path maths, the follower's laws, the rail, the intake assist and the
teleop limiter give the same numbers (the tests check the driver assist against the maths bit for bit).

The published vendordep (2027.0.0-alpha-2) still has the old API. This one has not been published.
`lib/PRECISION-DRIVE.md` and `lib/precision-drive.patch` are the change Precision-Drive needs.

## The package

| Old | New |
|---|---|
| `frc.team5712.path.wpilib.*` | `frc.team5712.myelin.*` |
| `frc.team5712.path.core`, `.follow`, `.plan`, `.sim` | unchanged |

Robot code needs one import: `frc.team5712.myelin.*`. The editor's generated `PathEditorNames.java` now imports
`frc.team5712.myelin.EventId`, `PathId` and `PointId`: save the project in the editor once to regenerate it.

## Setting up

| Old | New |
|---|---|
| `PathLibrary.loadAll()` then `new Pathfinding(paths, config, pose, velocity, output, redFrame)` | `Myelin.load(drive, pose, velocity, output)` |
| `PathLibrary.loadAll(File dir)` | `Myelin.load(dir, drive, pose, velocity, output)` |
| `PathLibrary.loadAll(File dir, RobotConfig robot)` | removed (the library's own tests still have it) |
| the `Mechanism drive` argument on every command method | given once, to `Myelin.load` |
| `FollowerConfig.defaults(robot).toBuilder().easeInPerSecond(8).build()` passed to `Pathfinding` | `myelin.withSettings(s -> s.easeInPerSecond(8))` |
| `FieldFrame.RED_HALF_TURN` passed to `Pathfinding` | the default |
| `FieldFrame.RED_MIRROR` passed to `Pathfinding` | `myelin.withMirroredField()` |
| `Pathfinding.withWheelForces(modules, drive)` | `myelin.withWheelForces(modules, drive)` |
| `Pathfinding.withFootprint(supplier)` | `myelin.withFootprint(supplier)` |
| `Pathfinding.withClock(seconds)` | `myelin.withClock(seconds)` |
| `Pathfinding.withFrame(Supplier<FieldFrame>)` | `myelin.withAlliance(BooleanSupplier isRed)` |
| robot code converting corner-origin poses, velocities and forces (Precision-Drive's `CenterFrame`) | `myelin.withCornerOrigin(fieldLength, fieldWidth)` |

`withSettings`, `withClock`, `withAlliance`, `withWheelForces`, `withMirroredField` and `withCornerOrigin` may be called at any time, before or after commands are built (a goal is converted when its command starts);
`withSettings` applies to commands built after it, the rest to every command.

## Commands

| Old | New |
|---|---|
| `otf.follow(drive, Paths.X)` | `myelin.follow(Paths.X)` |
| `otf.to(drive, pose)` | `myelin.driveTo(pose)` |
| `otf.toPoint(drive, Points.X, heading)` | `myelin.driveTo(Points.X, heading)` |
| `otf.toTarget(drive, supplier)` | `myelin.driveToMeasured(supplier)` |
| `otf.thenFollow(drive, Paths.X)` | `myelin.driveToThenFollow(Paths.X)` |
| `FollowPathCommand`, `PathfindCommand` | `PathCommand` (one type, returned by all of the above) |
| `new FollowPathCommand(name, drive, follower, pose, velocity, output, redFrame)` | removed: `myelin.follow(name)`. To drive a `PathFollower` yourself, write a command against `frc.team5712.path.follow.PathFollower` |
| `command.withMovingGoal(supplier)` | unchanged |
| `command.withMovingGoal(supplier, smoothingSeconds)` | removed: filter the goal before handing it over (`TagGoal`) |
| `command.finishWhen(condition)` | unchanged |
| `PathfindCommand.withTolerance(meters, heading)` | `PathCommand.withTolerance`, now on drawn paths too |
| `PathfindCommand.setTolerance(meters, heading)` | removed: `command = command.withTolerance(...)` |
| `PathfindCommand.withFootprint(supplier)` | `PathCommand.withFootprint` |
| `PathfindCommand.replanAbove(meters)`, `.replan()` | removed (unused). The 0.2 m default stays; `command.onTheFly().requestReplan()` asks for one |
| `PathfindCommand.currentGoal(frame)` | removed (unused) |
| `PathfindCommand.onTheFly()` | `PathCommand.onTheFly()` |
| `FollowPathCommand.follower()` | `PathCommand.follower()` (on a planned path too: the current one, or null) |
| `command.withClock(...)`, `command.withFrame(...)` | removed from commands: `myelin.withClock`, `myelin.withAlliance` |
| `FollowPathCommand.withWheelForces(robot, modules, drive)` | removed from commands: `myelin.withWheelForces(modules, drive)` |
| `FollowPathCommand.continuingFrom(previous)` | removed: automatic. A path that ends still moving leaves its last command, and a path that starts within 0.1 s carries on from it |

On `driveToThenFollow`, `withMovingGoal`, `finishWhen` and `withTolerance` are now about the drawn path's end
(they used to apply to the drive to its start).

## Events

| Old | New |
|---|---|
| `paths.bindEvent(Events.X, command)` | `myelin.on(Events.X, command)` |
| `paths.requireAllEventsBound()` | `myelin.requireAllEventsBound()` |
| `paths.unboundEventNames()`, `paths.eventNames()` | `myelin.unboundEventNames()`, `myelin.eventNames()` |
| `command.withEvents(paths)` | removed: every path fires the library's events |
| `command.onEvent(Events.X, command)` (one command's own binding) | removed: `myelin.on` |
| `paths.eventCommand(name)` | removed (internal) |

## What was loaded

| Old | New |
|---|---|
| `paths.get(Paths.X)` | `myelin.path(Paths.X)` |
| `paths.all()` | `myelin.pathNames()` (then `myelin.path(name)`) |
| `paths.robot()` | `myelin.robot()` |
| `paths.namedPoint(Points.X)` (a `double[]`) | `myelin.point(Points.X)` (a `Translation2d`) |
| `paths.namedPoints()` | `myelin.pointNames()` |
| `paths.pathfinder()` | `myelin.pathfinder()` |
| `paths.buildMillis()`, `fieldMillis()`, `warmUpMillis()` | `myelin.loadMillis()` (building the paths plus the field, whose time includes the warm-up) |
| `paths.requireNames(Class)` | removed from the public API: `Myelin.load` runs the check itself |
| `paths.loadField(...)`, `pathfinder(String)`, `widePathfinder()`, `widePathfinder(String)`, `footprintNames()`, `hasFieldFile()` | not public |
| `PathLibrary.SUFFIX`, `FIELD_FILE`, `PROJECT_FILE`, `PROJECT_SCHEMA`, `NAMES_CLASS`, `DEFAULT_FIELD_LENGTH`, `DEFAULT_FIELD_WIDTH`, `OPEN_FLOOR_METERS` | not public |
| `PathLibrary` | not public: `Myelin` |

## Driving by hand

| Old | New |
|---|---|
| `new DriveLimiter(paths.robot())` | `myelin.driverAssist()` |
| `limiter.reset(measuredVelocity)` | `assist.reset()` (it reads the velocity itself) |
| `limiter.limit(wanted, dt)` + `limiter.wheelForces(modules, heading)` + `drive.driveFieldVelocity(v, fx, fy)` | `assist.drive(wanted)` |
| `new RailDrive(followerConfig)` | `myelin.driverAssist()` |
| `assist.reset(measuredVelocity)` | `assist.reset()` |
| `assist.onRail(rail, pose, driver, maxSpeed, dt)` + `wheelForces` + send | `assist.driveOnRail(rail, driver, maxSpeed)` |
| `assist.towardPiece(pieces, pose, robotToIntake, driver, maxSpeed, dt)` + `wheelForces` + send | `assist.driveTowardPiece(pieces, robotToIntake, driver)` |
| `assist.towardPiece(..., maxSpeed, dt, eagerness)` | `assist.driveTowardPiece(pieces, robotToIntake, driver, eagerness)` |
| `assist.wheelForces(modules, heading)` | removed: sent for you when `myelin.withWheelForces` is set |
| `assist.wanted()`, `assist.chosenPiece()` | unchanged |
| `RailDrive.choosePiece(pieces, intake, driver)` | removed (unused): `frc.team5712.path.follow.PieceAssist.choose` |
| `RailDrive.rail(point, direction)` | `Rail.through(point, direction)` |
| `frc.team5712.path.follow.Rail` built from doubles in robot code | `frc.team5712.myelin.Rail`: `Rail.through(Translation2d, Rotation2d)`, `Rail.between(Translation2d, Translation2d)`, `.withHeading(Rotation2d)`, `.withEnds(start, end)`, `.withPullIn(share)`, `.asWritten()`, and getters (`point()`, `direction()`, `heading()` as an `Optional`, `startMeters()`, `endMeters()`, `pullIn()`) |

Things to know:

- A test that called `RailDrive` or `DriveLimiter` like a function (pose and `dt` in, velocity out) now needs a
  fake robot: `Myelin.load(dir, null, () -> pose, () -> velocity, v -> sent = v).withClock(() -> time)`, then
  `myelin.driverAssist()`. `lib/precision-drive.patch` does this in Precision-Drive's `TestRobot`.
- Each call now **sends** the command (velocity, and wheel forces if `withWheelForces` is set) and returns the
  velocity it sent, for logging. Robot code no longer works out `dt`, fetches the forces or calls the drivetrain.
- `maxSpeed` is gone from the piece assist: it was never used.
- A `Rail` is written for blue and turned for red when the assist is reset (what Precision-Drive's
  `Rail.forAlliance()` did). `rail.asWritten()` turns that off.
- A new `Rail` pulls on as fast as the robot can, as `follow.Rail` did. Precision-Drive's own `Rail` defaulted to
  `DriveTuning.RAIL_PULL_IN`: it now has to say `.withPullIn(DriveTuning.RAIL_PULL_IN)`.
- The driver assist is in the robot's own frame, corner origin or not: it reads the pose as the robot writes it.
- The loop time is the library clock's (`Timer.getTimestamp()` unless `withClock`), guarded to 0.001 to 0.1 s as
  Precision-Drive's commands guarded it.
- Feed-forward, unchanged from before but worth knowing: plain `drive` sends the limiter's own step as the push
  (as `DriveLimiter.wheelForces` did); the rail and the piece assist send the plan's part of it, held to the
  traction limit with its margin (as `RailDrive.wheelForces` did). `driveTowardPiece` with no piece in view is
  the second kind, as `towardPiece` was.

## Unchanged

`TagGoal`, `PieceMap`, `WheelForceDrive`, `PathId`, `EventId`, `PointId` (new package only). Everything in
`core`, `follow`, `plan` and `sim`, except:

| Old | New |
|---|---|
| `PathFollower.bindGoal(goal, smoothingSeconds)` | removed: `bindGoal(goal)` |
| `OnTheFly.withMovingGoal(goal, smoothingSeconds)` | removed: `withMovingGoal(goal)` |
| bench bridge: `"goalSmoothingSeconds"` on `load` and `otf`; `OursV2(goal_smoothing=...)` | removed |
| (new) | `RailFollower.limiterAcceleration()`: the limiter's step, for plain driving's feed-forward |

No longer public (the library's own wiring): `Conversions`, `PathTelemetry`. The telemetry keys under
`/Telemetry/Path/<name>/` and `/Telemetry/PathFollower/` are the same.
