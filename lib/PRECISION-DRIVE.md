# Precision-Drive on the smaller API

A draft, for Joe to apply or not. Precision-Drive itself has not been touched.

`lib/precision-drive.patch` is the whole change, made against `library-drive` at `15a46fe` (2026-11-28).
It was built in a scratch copy of that commit with the library compiled in from this worktree
(`./gradlew build --offline -PpathLib=<this repo>/lib`): it compiles, formats (spotless ran), and all 32
tests pass, the 16 rail drives and 9 piece-assist tests among them. It has not run in the CTRE simulator
or on a robot. `git apply --check` says it applies cleanly.

```powershell
git -C C:\Users\joeoj\Downloads\Precision-Drive apply C:\path\to\path-editor\lib\precision-drive.patch
```

Until a vendordep with the new API is published, the patched project only builds with `-PpathLib=`:
`vendordeps/Myelin.json` (2027.0.0-alpha-2) is the old API.

## What it changes

16 files, 184 lines added, 459 removed.

| File | Change |
|---|---|
| `subsystems/DriveMechanism.java` | `paths` and `pathfinding()` become one public `myelin`, built with `Myelin.load(...).withCornerOrigin(...).withWheelForces(...).withSettings(...)`. No `CenterFrame` lambdas. |
| `commands/DriveToPose.java`, `DriveToTag.java` | `myelin.driveTo` / `driveToMeasured`, poses passed as they are; `withTolerance` chained (`setTolerance` is gone). |
| `commands/TeleopDrive.java` | `DriverAssist.drive(wanted)` replaces the limiter, the `dt` sum, the forces and the send. |
| `commands/DriveOnRail.java` | `DriverAssist.driveOnRail(rail, driver, maxSpeed)`. The library flips the rail for red. |
| `commands/IntakeAssist.java` | `DriverAssist.driveTowardPiece(pieces, ROBOT_TO_INTAKE, driver, PIECE_EAGERNESS)`. |
| `opmodes/TeleopOpMode.java` | the trench is the library's `Rail`, with `.withPullIn(DriveTuning.RAIL_PULL_IN)`. |
| `utils/DriveTuning.java` | `EASE_IN` is public; `follower(robot)` is gone (it is `withSettings` now). |
| `utils/CenterFrame.java`, `utils/Rail.java`, `CenterFrameTest.java` | deleted. The library's `AdaptersTest.aCornerOriginRobotDrivesTheSamePath` and `DriverAssistTest.aRailIsTurnedForRed` cover what they did. |
| `vision/TagTracker.java`, `PieceTracker.java` | the import's package only. |
| `TestRobot.java`, `RailTest.java`, `PieceAssistTest.java` | see below. |

## Things to look at before applying

1. **The tests need a fake robot now.** `RailDrive` took the pose and `dt` as arguments, so a test called it
   like a function. `DriverAssist` reads the pose, velocity and clock from what `Myelin.load` was given, so
   `TestRobot` now loads the library once on `src/main/deploy/paths` and holds a static pose, velocity and
   clock that each test sets before a loop. This is the cost of having the assist send the command itself.
2. **The rail's pull-in has to be said.** Precision-Drive's `Rail` defaulted to `DriveTuning.RAIL_PULL_IN`
   (0.5). The library's pulls as fast as the robot can unless told, so the patch adds
   `.withPullIn(DriveTuning.RAIL_PULL_IN)` wherever a rail is made. Leave it off one and that rail yanks.
3. **The clock.** The three teleop commands timed their loops on the Phoenix clock
   (`Utils.getCurrentTimeSeconds()`); the library uses `Timer.getTimestamp()`, as the path commands always
   did. Only the difference between two readings is used. `myelin.withClock(Utils::getCurrentTimeSeconds)`
   puts everything on the Phoenix clock if that matters.
4. **`RailDrive.choosePiece` is gone**, so `PieceAssistTest` has a ten-line helper over the library's
   `PieceAssist.choose`.
5. **`DriveToPose` and `DriveToTag` could now be one line each** (`drivetrain.myelin.driveTo(pose)`), with no
   wrapper class. The patch keeps the classes, since lessons point at them.
6. `deploy/paths/README.md` says the library is `frc.team5712.path`; robot code now imports
   `frc.team5712.myelin`. Not changed by the patch.
