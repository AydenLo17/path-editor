package frc.team5712.myelin;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.team5712.path.core.FieldFrame;
import frc.team5712.path.core.FieldSpeeds;
import frc.team5712.path.core.RobotConfig;
import frc.team5712.path.core.Vec2;
import frc.team5712.path.follow.FollowerConfig;
import frc.team5712.path.follow.OutputLimiter;
import frc.team5712.path.follow.PieceAssist;
import frc.team5712.path.follow.RailFollower;
import frc.team5712.path.follow.WheelForces;
import java.io.File;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * The driver assist is wiring, not a law: each of its three ways to drive must send exactly what the maths in
 * {@code frc.team5712.path.follow} gives when called by hand, bit for bit, with the wheel forces that go with it.
 */
class DriverAssistTest {
  private static final RobotConfig ROBOT = RobotConfig.DEFAULT;
  private static final Translation2d[] MODULES = {
    new Translation2d(0.29, 0.29), new Translation2d(0.29, -0.29),
    new Translation2d(-0.29, 0.29), new Translation2d(-0.29, -0.29)
  };
  private static final double[] MODULE_X = {0.29, 0.29, -0.29, -0.29};
  private static final double[] MODULE_Y = {0.29, -0.29, 0.29, -0.29};

  /** A robot with the three-argument drive: keeps the last forces, and moves as commanded each loop. */
  private static final class Rig {
    final Bot bot;
    final Myelin myelin;
    double[] forcesX = {};
    double[] forcesY = {};
    double dt; // the last loop's length, as the assist's clock saw it

    Rig(File dir, Pose2d start) {
      bot = new Bot(start);
      myelin = bot.myelin(dir).withWheelForces(MODULES, (v, fx, fy) -> {
        bot.command = v;
        forcesX = fx;
        forcesY = fy;
      });
    }

    /** One loop of time, the robot moving at its last command. */
    void tick() {
      double before = bot.t;
      bot.t += Bot.LOOP;
      dt = bot.t - before;
      bot.velocity = bot.command;
      bot.pose = new Pose2d(bot.pose.getX() + bot.velocity.vx * Bot.LOOP, bot.pose.getY() + bot.velocity.vy * Bot.LOOP,
          new Rotation2d(bot.pose.getRotation().getRadians() + bot.velocity.omega * Bot.LOOP));
    }
  }

  private static void assertSame(FieldSpeeds want, ChassisVelocities got, String what) {
    assertEquals(want.vxMetersPerSecond(), got.vx, 0.0, what + " vx");
    assertEquals(want.vyMetersPerSecond(), got.vy, 0.0, what + " vy");
    assertEquals(want.omegaRadPerSec(), got.omega, 0.0, what + " omega");
  }

  /** Plain teleop is the paths' limiter and nothing else: what {@code OutputLimiter} gives, and its push. */
  @Test
  void plainDrivingIsTheLimiterBitForBit(@TempDir File dir) {
    Rig rig = new Rig(dir, new Pose2d(1.0, 2.0, new Rotation2d(0.4)));
    DriverAssist assist = rig.myelin.driverAssist();
    OutputLimiter limiter = new OutputLimiter(ROBOT);
    WheelForces forces = new WheelForces(ROBOT, MODULE_X, MODULE_Y);
    rig.bot.velocity = new ChassisVelocities(0.5, -0.2, 0.1);
    rig.bot.command = rig.bot.velocity;
    assist.reset();
    limiter.reset(new FieldSpeeds(0.5, -0.2, 0.1));
    Random sticks = new Random(5712);
    ChassisVelocities wanted = new ChassisVelocities();
    double largestStep = 0.0;
    for (int i = 0; i < 400; i++) {
      if (i % 25 == 0) { // a new full-stick slam every half second
        wanted = new ChassisVelocities(8 * sticks.nextDouble() - 4, 8 * sticks.nextDouble() - 4, 12 * sticks.nextDouble() - 6);
      }
      double heading = rig.bot.pose.getRotation().getRadians();
      ChassisVelocities before = rig.bot.command;
      rig.tick();
      ChassisVelocities sent = assist.drive(wanted);
      FieldSpeeds want = limiter.limit(new FieldSpeeds(wanted.vx, wanted.vy, wanted.omega), rig.dt);
      assertSame(want, sent, "loop " + i);
      assertSame(want, rig.bot.command, "sent to the drivetrain, loop " + i);
      // the heading the forces were worked out with is the pose's when it was sent: after this loop's move
      double[][] push = forces.forAcceleration(limiter.acceleration(), rig.bot.pose.getRotation().getRadians());
      assertArrayEquals(push[0], rig.forcesX, 0.0, "forces x, loop " + i + " (heading before " + heading + ")");
      assertArrayEquals(push[1], rig.forcesY, 0.0, "forces y, loop " + i);
      largestStep = Math.max(largestStep, Math.hypot(sent.vx - before.vx, sent.vy - before.vy));
    }
    assertTrue(largestStep > 0.05 && largestStep <= ROBOT.tractionMetersPerSecondSquared() * Bot.LOOP + 1e-9,
        "the slams were spread over many loops, each within the traction limit: " + largestStep);
    assertSame(new FieldSpeeds(rig.bot.command.vx, rig.bot.command.vy, rig.bot.command.omega), assist.lastCommand(), "last");
  }

  /** On a rail it is {@code RailFollower}, with the library's settings, and its feed-forward. */
  @Test
  void aRailIsTheRailFollowerBitForBit(@TempDir File dir) {
    Rig rig = new Rig(dir, new Pose2d(0.0, 2.2, new Rotation2d(0.3)));
    rig.myelin.withSettings(s -> s.easeInPerSecond(8.0));
    DriverAssist assist = rig.myelin.driverAssist();
    RailFollower byHand = new RailFollower(FollowerConfig.defaults(ROBOT).toBuilder().easeInPerSecond(8.0).build());
    WheelForces forces = new WheelForces(ROBOT, MODULE_X, MODULE_Y);
    Rail rail = Rail.through(new Translation2d(0.0, 1.0), Rotation2d.ZERO).withHeading(Rotation2d.ZERO).withPullIn(0.5);
    frc.team5712.path.follow.Rail line =
        frc.team5712.path.follow.Rail.through(0.0, 1.0, 0.0).withHeading(0.0).withPullIn(0.5);
    rig.bot.velocity = new ChassisVelocities(1.0, 0.0, 0.0);
    rig.bot.command = rig.bot.velocity;
    assist.reset();
    byHand.reset(new FieldSpeeds(1.0, 0.0, 0.0));
    ChassisVelocities sticks = new ChassisVelocities(3.0, 0.4, 0.0);
    for (int i = 0; i < 150; i++) {
      rig.tick();
      Pose2d pose = rig.bot.pose;
      ChassisVelocities sent = assist.driveOnRail(rail, sticks, 4.0);
      FieldSpeeds want = byHand.step(line, Conversions.toPose(pose), new FieldSpeeds(3.0, 0.4, 0.0), 4.0, rig.dt);
      assertSame(want, sent, "loop " + i);
      double[][] push = forces.forAcceleration(byHand.commandedAcceleration(), pose.getRotation().getRadians());
      assertArrayEquals(push[0], rig.forcesX, 0.0, "forces x, loop " + i);
      assertArrayEquals(push[1], rig.forcesY, 0.0, "forces y, loop " + i);
      assertSame(byHand.wanted(), assist.wanted(), "wanted, loop " + i);
    }
    assertEquals(1.0, rig.bot.pose.getY(), 0.02, "and it is on the line");
    assertEquals(0.0, rig.bot.pose.getRotation().getDegrees(), 1.0, "at the rail's heading");
  }

  /** A rail written for blue is turned for red as a pose is; one marked as written is left alone. */
  @Test
  void aRailIsTurnedForRed(@TempDir File dir) {
    Bot bot = new Bot(new Pose2d(0.0, 0.0, new Rotation2d(0.0)));
    Rail rail = Rail.through(new Translation2d(3.0, 1.0), Rotation2d.fromDegrees(30)).withHeading(Rotation2d.fromDegrees(90))
        .withEnds(-1.0, 2.0).withPullIn(0.3);
    Myelin centre = bot.myelin(dir);
    frc.team5712.path.follow.Rail blue = rail.line(centre, FieldFrame.BLUE);
    assertEquals(3.0, blue.xMeters(), 0.0);
    assertEquals(1.0, blue.yMeters(), 0.0);
    assertEquals(30.0, Math.toDegrees(blue.directionRadians()), 1e-9);
    assertEquals(90.0, Math.toDegrees(blue.headingRadians()), 1e-9);
    assertEquals(-1.0, blue.startMeters(), 0.0);
    assertEquals(2.0, blue.endMeters(), 0.0);
    assertEquals(0.3, blue.pullIn(), 0.0);

    frc.team5712.path.follow.Rail red = rail.line(centre, FieldFrame.RED_HALF_TURN);
    assertEquals(-3.0, red.xMeters(), 1e-12);
    assertEquals(-1.0, red.yMeters(), 1e-12);
    assertEquals(-150.0, Math.toDegrees(red.directionRadians()), 1e-9);
    assertEquals(-90.0, Math.toDegrees(red.headingRadians()), 1e-9);
    assertEquals(-1.0, red.startMeters(), 0.0, "distances along it keep their meaning");
    assertEquals(2.0, red.endMeters(), 0.0);
    assertEquals(0.3, red.pullIn(), 0.0);

    frc.team5712.path.follow.Rail mirrored = rail.line(centre, FieldFrame.RED_MIRROR);
    assertEquals(-3.0, mirrored.xMeters(), 1e-12);
    assertEquals(1.0, mirrored.yMeters(), 1e-12);
    assertEquals(150.0, Math.toDegrees(mirrored.directionRadians()), 1e-9);
    assertEquals(90.0, Math.toDegrees(mirrored.headingRadians()), 1e-9);

    // from the blue corner, red is the far corner's view: Precision-Drive's Rail.forAlliance
    Myelin corner = bot.myelin(dir).withCornerOrigin(16.54, 8.07);
    frc.team5712.path.follow.Rail far = rail.line(corner, FieldFrame.RED_HALF_TURN);
    assertEquals(16.54 - 3.0, far.xMeters(), 1e-12);
    assertEquals(8.07 - 1.0, far.yMeters(), 1e-12);
    assertEquals(-150.0, Math.toDegrees(far.directionRadians()), 1e-9);
    assertEquals(-90.0, Math.toDegrees(far.headingRadians()), 1e-9);
    assertEquals(blue, rail.line(corner, FieldFrame.BLUE), "and blue is as written");

    assertEquals(blue, rail.asWritten().line(centre, FieldFrame.RED_HALF_TURN));

    // the assist reads the alliance when it is reset
    bot.red = true;
    Rig rig = new Rig(dir, new Pose2d(-2.0, 0.5, Rotation2d.k180deg));
    rig.bot.red = true;
    DriverAssist assist = rig.myelin.driverAssist();
    Rail trench = Rail.through(new Translation2d(0.0, 1.0), Rotation2d.ZERO);
    assist.reset();
    for (int i = 0; i < 150; i++) {
      rig.tick();
      assist.driveOnRail(trench, new ChassisVelocities(-2.0, 0.0, 0.0), 4.0);
    }
    assertEquals(-1.0, rig.bot.pose.getY(), 0.02, "held to the red side's line");

    Rail between = Rail.between(new Translation2d(1.0, 1.0), new Translation2d(1.0, 4.0));
    frc.team5712.path.follow.Rail platform = between.line(centre, FieldFrame.BLUE);
    assertEquals(90.0, Math.toDegrees(platform.directionRadians()), 1e-9);
    assertEquals(0.0, platform.startMeters(), 0.0);
    assertEquals(3.0, platform.endMeters(), 1e-12);
    assertTrue(Double.isNaN(platform.headingRadians()), "the heading is the driver's");
    assertTrue(Double.isInfinite(platform.pullIn()), "and it pulls as fast as the robot can unless told");
    assertThrows(IllegalArgumentException.class, () -> Rail.between(new Translation2d(1, 1), new Translation2d(1, 1)));
    assertThrows(IllegalArgumentException.class, () -> between.withPullIn(0.0));
  }

  /** Toward a piece it is {@code PieceAssist}'s choice and nudge through the same follower. */
  @Test
  void thePieceAssistIsPieceAssistBitForBit(@TempDir File dir) {
    Rig rig = new Rig(dir, new Pose2d(0.0, 0.0, new Rotation2d(0.0)));
    DriverAssist assist = rig.myelin.driverAssist();
    RailFollower byHand = new RailFollower(FollowerConfig.defaults(ROBOT));
    WheelForces forces = new WheelForces(ROBOT, MODULE_X, MODULE_Y);
    Transform2d robotToIntake = new Transform2d(new Translation2d(0.40, 0.0), Rotation2d.ZERO);
    List<Translation2d> pieces = List.of(new Translation2d(2.2, 0.25), new Translation2d(1.5, -1.5));
    List<Vec2> points = List.of(new Vec2(2.2, 0.25), new Vec2(1.5, -1.5));
    rig.bot.velocity = new ChassisVelocities(2.0, 0.0, 0.0);
    rig.bot.command = rig.bot.velocity;
    assist.reset();
    byHand.reset(new FieldSpeeds(2.0, 0.0, 0.0));
    FieldSpeeds driver = new FieldSpeeds(3.0, 0.0, 0.0);
    Optional<Vec2> chosen = Optional.empty();
    double closest = Double.POSITIVE_INFINITY;
    for (int i = 0; i < 40; i++) {
      rig.tick();
      Pose2d pose = rig.bot.pose;
      Pose2d intake = pose.transformBy(robotToIntake);
      Vec2 mouth = new Vec2(intake.getX(), intake.getY());
      ChassisVelocities sent = assist.driveTowardPiece(pieces, robotToIntake, new ChassisVelocities(3.0, 0.0, 0.0), 2.0);
      chosen = PieceAssist.choose(points, mouth, driver, chosen);
      FieldSpeeds want = chosen.isEmpty() ? byHand.step(driver, rig.dt)
          : byHand.step(driver, PieceAssist.nudge(driver, mouth, chosen.get(), 2.0), rig.dt);
      assertSame(want, sent, "loop " + i);
      double[][] push = forces.forAcceleration(byHand.commandedAcceleration(), pose.getRotation().getRadians());
      assertArrayEquals(push[0], rig.forcesX, 0.0, "forces x, loop " + i);
      assertArrayEquals(push[1], rig.forcesY, 0.0, "forces y, loop " + i);
      assertEquals(chosen.map(v -> new Translation2d(v.x(), v.y())), assist.chosenPiece(), "the piece, loop " + i);
      closest = Math.min(closest, intake.getTranslation().getDistance(pieces.get(0)));
    }
    assertTrue(closest < 0.05, "the intake's mouth met the piece 25 cm off the driver's line: " + closest + " m");
    // the default eagerness is PieceAssist's
    Rig plain = new Rig(dir, new Pose2d(0.0, 0.0, new Rotation2d(0.0)));
    DriverAssist a = plain.myelin.driverAssist();
    RailFollower b = new RailFollower(FollowerConfig.defaults(ROBOT));
    plain.bot.velocity = new ChassisVelocities(2.0, 0.0, 0.0);
    a.reset();
    b.reset(new FieldSpeeds(2.0, 0.0, 0.0));
    plain.tick();
    ChassisVelocities sent = a.driveTowardPiece(pieces, robotToIntake, new ChassisVelocities(3.0, 0.0, 0.0));
    Pose2d intake = plain.bot.pose.transformBy(robotToIntake);
    Vec2 mouth = new Vec2(intake.getX(), intake.getY());
    assertSame(b.step(driver, PieceAssist.nudge(driver, mouth, points.get(0), PieceAssist.EAGERNESS), plain.dt), sent, "default");
    // and with nothing in view it is the driver's velocity through the limiter
    plain.bot.velocity = new ChassisVelocities(2.0, 0.0, 0.0);
    a.reset();
    b.reset(new FieldSpeeds(2.0, 0.0, 0.0));
    plain.tick();
    assertSame(b.step(driver, plain.dt), a.driveTowardPiece(List.of(), robotToIntake, new ChassisVelocities(3.0, 0.0, 0.0)), "no piece");
    assertEquals(Optional.empty(), a.chosenPiece());
  }

  /** A skipped loop can't ask for a leap, and an assist never reset starts from the measured velocity. */
  @Test
  void theLoopTimeIsGuarded(@TempDir File dir) {
    Rig rig = new Rig(dir, new Pose2d(0.0, 0.0, new Rotation2d(0.0)));
    rig.bot.velocity = new ChassisVelocities(2.0, 0.0, 0.0);
    DriverAssist assist = rig.myelin.driverAssist();
    OutputLimiter limiter = new OutputLimiter(ROBOT);
    limiter.reset(new FieldSpeeds(2.0, 0.0, 0.0));
    rig.bot.t += Bot.LOOP;
    FieldSpeeds stop = new FieldSpeeds(0.0, 0.0, 0.0);
    // never reset: the first call resets, then takes the shortest loop
    assertSame(limiter.limit(stop, DriverAssist.MIN_LOOP_SECONDS), assist.drive(new ChassisVelocities()), "first");
    rig.bot.t += 3.0; // the robot was disabled for a while
    assertSame(limiter.limit(stop, DriverAssist.MAX_LOOP_SECONDS), assist.drive(new ChassisVelocities()), "after a gap");
  }
}
