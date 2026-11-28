package frc.team5712.myelin;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.team5712.path.core.PathFile;
import frc.team5712.path.core.PathSpec;
import frc.team5712.path.core.Waypoint;
import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * The options may be set in any order: what a student writes first must not change where the robot goes. And the
 * few things robot code reads back come in the robot's own frame.
 */
class SetupOrderTest {
  private static final double LENGTH = 16.54;
  private static final double WIDTH = 8.07;

  /** A goal written before {@code withCornerOrigin} is called is still read from the corner. */
  @Test
  void aGoalBuiltBeforeTheCornerOriginIsSetGoesToTheSamePlace(@TempDir File dir) {
    // the middle's (2, 1, 0°), written from the blue corner
    Pose2d cornerGoal = new Pose2d(LENGTH / 2 - 2.0, WIDTH / 2 - 1.0, Rotation2d.k180deg);
    Pose2d start = new Pose2d(LENGTH / 2, WIDTH / 2, Rotation2d.k180deg);

    Bot after = new Bot(start);
    Myelin optionFirst = after.myelin(dir).withCornerOrigin(LENGTH, WIDTH);
    after.run(optionFirst.driveTo(cornerGoal), 8.0);
    assertEquals(0.0, after.distanceTo(cornerGoal), 0.02, "the option, then the command");

    Bot before = new Bot(start);
    Myelin commandFirst = before.myelin(dir);
    PathCommand built = commandFirst.driveTo(cornerGoal);
    commandFirst.withCornerOrigin(LENGTH, WIDTH);
    before.run(built, 8.0);
    assertEquals(0.0, before.distanceTo(cornerGoal), 0.02, "the command, then the option");
    assertEquals(after.pose.getX(), before.pose.getX(), 1e-9, "and loop for loop the same drive");
    assertEquals(after.pose.getY(), before.pose.getY(), 1e-9);
  }

  /** A named point comes back as the robot writes poses, and driving to it by name ends on it. */
  @Test
  void aNamedPointIsInTheRobotsFrame(@TempDir File dir) throws IOException {
    Files.writeString(dir.toPath().resolve(".pathproject.json"),
        "{\"schema\": 2, \"namedPoints\": [{\"name\": \"Depot\", \"x\": 2.0, \"y\": 1.0}]}", StandardCharsets.UTF_8);
    PathFile.write(PathSpec.of(List.of(Waypoint.at(-2, 0, 0), Waypoint.at(0, 0, 0))).withLimits(4, 6),
        dir.toPath().resolve("Any.path.json"));

    Bot centre = new Bot(new Pose2d(0.0, 0.0, new Rotation2d(0.0)));
    Translation2d fromTheMiddle = centre.myelinWithField(dir).point("Depot");
    assertEquals(2.0, fromTheMiddle.getX(), 1e-12);
    assertEquals(1.0, fromTheMiddle.getY(), 1e-12);

    Bot corner = new Bot(new Pose2d(LENGTH / 2, WIDTH / 2, Rotation2d.k180deg));
    Myelin myelin = corner.myelinWithField(dir).withCornerOrigin(LENGTH, WIDTH);
    Translation2d fromTheCorner = myelin.point("Depot");
    assertEquals(LENGTH / 2 - 2.0, fromTheCorner.getX(), 1e-12, "the same spot, written from the blue corner");
    assertEquals(WIDTH / 2 - 1.0, fromTheCorner.getY(), 1e-12);

    corner.run(myelin.driveTo("Depot", Rotation2d.k180deg), 8.0);
    assertEquals(0.0, corner.pose.getTranslation().getDistance(fromTheCorner), 0.02,
        "driving to the point by name ends on the point it reports");
  }

  /** A library loaded without a drivetrain (as a robot project's own tests load it) still gives commands. */
  @Test
  void aLibraryWithNoDrivetrainRequiresNothing(@TempDir File dir) throws IOException {
    PathFile.write(PathSpec.of(List.of(Waypoint.at(-2, 0, 0), Waypoint.at(0, 0, 0))).withLimits(4, 6),
        dir.toPath().resolve("Any.path.json"));
    Myelin myelin = Myelin.load(dir, null, () -> new Pose2d(), () -> new org.wpilib.math.kinematics.ChassisVelocities(),
        v -> {});
    assertTrue(myelin.follow("Any").requirements().isEmpty());
    assertTrue(myelin.driveTo(new Pose2d()).requirements().isEmpty());
  }
}
