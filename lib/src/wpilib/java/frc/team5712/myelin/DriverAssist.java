package frc.team5712.myelin;

import frc.team5712.path.core.FieldFrame;
import frc.team5712.path.core.FieldSpeeds;
import frc.team5712.path.core.Vec2;
import frc.team5712.path.follow.FollowerConfig;
import frc.team5712.path.follow.PieceAssist;
import frc.team5712.path.follow.RailFollower;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Driving by hand, at the limits the paths are planned to. The driver's sticks go in as a field-relative
 * velocity; this decides how fast the robot may get there, so a full-stick slam doesn't spin the wheels, and
 * sends it to the drivetrain with each wheel's push (the feed-forward, if the drivetrain takes it). Three ways
 * to drive, one call each loop:
 *
 * <pre>
 * DriverAssist assist = myelin.driverAssist();     // one per command, in its constructor
 *
 * assist.reset();                                  // when the command starts
 *
 * assist.drive(fromTheSticks);                                              // plain teleop
 * assist.driveOnRail(rail, fromTheSticks, maxSpeed);                        // held to a line
 * assist.driveTowardPiece(pieces, robotToIntake, fromTheSticks);            // nudged onto a game piece
 * </pre>
 *
 * It reads the robot's pose, velocity and the clock from what {@link Myelin#load} was given. Everything here is
 * in the frame the robot's pose is in: the sticks' velocity, the rail and the pieces.
 *
 * <p>The maths is in {@code frc.team5712.path.follow}: {@code OutputLimiter} (the one limiter, the paths' too),
 * {@code RailLaw} and {@code PieceAssist}.
 */
public final class DriverAssist {
  /** A loop is taken to be at least this long and at most this long, so a skipped loop can't ask for a leap. */
  static final double MIN_LOOP_SECONDS = 0.001;
  static final double MAX_LOOP_SECONDS = 0.1;

  private final Myelin myelin;
  private RailFollower follower;
  /** The settings the follower was built with: it is rebuilt at a reset if they have changed since. */
  private FollowerConfig builtWith;
  /** The last rail driven and its line in this alliance's frame: only one is kept, so nothing grows. */
  private Rail lastRail;
  private frc.team5712.path.follow.Rail lastLine;
  private FieldFrame frame = FieldFrame.BLUE;
  private double lastTime = Double.NaN;
  private Optional<Translation2d> chosenPiece = Optional.empty();
  private ChassisVelocities lastCommand = new ChassisVelocities();

  DriverAssist(Myelin myelin) {
    this.myelin = myelin;
    this.builtWith = myelin.settings;
    this.follower = new RailFollower(builtWith);
  }

  /**
   * Call when the command starts. It starts from the robot's measured velocity, so a robot already moving isn't
   * asked to stop in one loop, reads the alliance (for {@link Rail}s written for blue), and forgets the piece
   * it was chasing.
   */
  public void reset() {
    if (builtWith != myelin.settings) { // withSettings was called since this was made
      builtWith = myelin.settings;
      follower = new RailFollower(builtWith);
    }
    follower.reset(Conversions.toFieldSpeeds(myelin.fieldVelocity.get()));
    frame = myelin.frame();
    lastRail = null;
    lastTime = myelin.clock.getAsDouble();
    chosenPiece = Optional.empty();
  }

  /** The time since the last loop, guarded; resets first if {@link #reset} was never called. */
  private double loopSeconds() {
    if (Double.isNaN(lastTime)) {
      reset();
    }
    double now = myelin.clock.getAsDouble();
    double dt = Math.clamp(now - lastTime, MIN_LOOP_SECONDS, MAX_LOOP_SECONDS);
    lastTime = now;
    return dt;
  }

  /**
   * One loop of plain teleop: the closest velocity to {@code sticks} the robot can reach this loop without
   * spinning its wheels or tipping, sent to the drivetrain.
   *
   * @return the velocity it sent, e.g. to log
   */
  public ChassisVelocities drive(ChassisVelocities sticks) {
    double dt = loopSeconds();
    FieldSpeeds command = follower.step(Conversions.toFieldSpeeds(sticks), dt);
    return send(command, follower.limiterAcceleration());
  }

  /**
   * One loop held to {@code rail}: the robot is pulled back onto the line (and to the rail's heading, if it has
   * one), and the part of {@code sticks} that points along the line drives it.
   *
   * @param maxSpeed the robot's top speed at full stick, m/s
   * @return the velocity it sent
   */
  public ChassisVelocities driveOnRail(Rail rail, ChassisVelocities sticks, double maxSpeed) {
    double dt = loopSeconds();
    if (rail != lastRail) {
      lastRail = rail;
      lastLine = rail.line(myelin, frame);
    }
    FieldSpeeds command = follower.step(lastLine, Conversions.toPose(myelin.pose.get()),
        Conversions.toFieldSpeeds(sticks), maxSpeed, dt);
    return send(command, follower.commandedAcceleration());
  }

  /**
   * One loop of intake assist: the driver's velocity, turned a little to line the intake up on the piece they
   * are heading for. The driver keeps their speed and their turning. With no such piece it is the driver's
   * velocity through the limiter.
   *
   * @param pieces the game pieces in view, on the field ({@link PieceMap#fieldPieces})
   * @param robotToIntake where the intake's mouth is on the robot
   * @return the velocity it sent
   */
  public ChassisVelocities driveTowardPiece(List<Translation2d> pieces, Transform2d robotToIntake,
      ChassisVelocities sticks) {
    return driveTowardPiece(pieces, robotToIntake, sticks, PieceAssist.EAGERNESS);
  }

  /**
   * {@link #driveTowardPiece(List, Transform2d, ChassisVelocities)} with the team's own eagerness: how hard the
   * nudge turns the driver toward the piece (1.5 unless given; 1 lines the intake up only on arrival, more
   * lines it up sooner and turns the robot's travel further). A feel number: set it with a driver on the robot.
   */
  public ChassisVelocities driveTowardPiece(List<Translation2d> pieces, Transform2d robotToIntake,
      ChassisVelocities sticks, double eagerness) {
    double dt = loopSeconds();
    FieldSpeeds driver = Conversions.toFieldSpeeds(sticks);
    Pose2d intake = myelin.pose.get().transformBy(robotToIntake);
    Vec2 mouth = new Vec2(intake.getX(), intake.getY());
    // stay with the piece chosen last loop unless another is clearly more in line with the stick
    List<Vec2> points = new ArrayList<>(pieces.size());
    for (Translation2d p : pieces) {
      points.add(new Vec2(p.getX(), p.getY()));
    }
    Optional<Vec2> picked = PieceAssist.choose(points, mouth, driver,
        chosenPiece.map(p -> new Vec2(p.getX(), p.getY())));
    chosenPiece = picked.map(v -> pieces.get(points.indexOf(v)));
    if (chosenPiece.isEmpty()) {
      return send(follower.step(driver, dt), follower.commandedAcceleration());
    }
    Vec2 piece = new Vec2(chosenPiece.get().getX(), chosenPiece.get().getY());
    // turn the driver's velocity to point the intake (not the robot's centre) at the piece
    FieldSpeeds command = follower.step(driver, PieceAssist.nudge(driver, mouth, piece, eagerness), dt);
    return send(command, follower.commandedAcceleration());
  }

  private ChassisVelocities send(FieldSpeeds command, FieldSpeeds acceleration) {
    lastCommand = myelin.output.send(command, acceleration, myelin.pose.get().getRotation().getRadians(), false);
    return lastCommand;
  }

  /** The piece the last {@link #driveTowardPiece} was nudging toward, if any. */
  public Optional<Translation2d> chosenPiece() {
    return chosenPiece;
  }

  /** What the rail or the nudge wanted on the last loop, before the limiter (for logging). */
  public ChassisVelocities wanted() {
    return Conversions.toChassisVelocities(follower.wanted());
  }

  /** The velocity sent on the last loop. */
  public ChassisVelocities lastCommand() {
    return lastCommand;
  }
}
