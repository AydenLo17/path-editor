package frc.team5712.myelin;

import frc.team5712.path.core.FieldFrame;
import frc.team5712.path.core.Pose;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * A line on the field the robot is held to while the driver drives along it, like a train on a rail: under a
 * trench, along a scoring platform. This is only the line: where it is, which way it runs, where it ends, and
 * which heading to hold. {@link DriverAssist#driveOnRail} does the driving.
 *
 * <pre>
 * Rail trench = Rail.through(new Translation2d(4.0, 1.0), Rotation2d.ZERO)   // along the field's x, at y = 1 m
 *     .withHeading(Rotation2d.ZERO)                                          // and facing that way
 *     .withPullIn(0.5);
 * </pre>
 *
 * Write it for the blue alliance, as the robot's pose is written: it is turned for red when the driver assist
 * is reset. {@link #asWritten} is for a rail that is where it is on either alliance.
 */
public final class Rail {
  private final Translation2d point;
  private final Rotation2d direction;
  private final Rotation2d heading; // null: the driver turns
  private final double startMeters;
  private final double endMeters;
  private final double pullIn;
  private final boolean flipped;

  private Rail(Translation2d point, Rotation2d direction, Rotation2d heading, double startMeters, double endMeters,
      double pullIn, boolean flipped) {
    this.point = point;
    this.direction = direction;
    this.heading = heading;
    this.startMeters = startMeters;
    this.endMeters = endMeters;
    this.pullIn = pullIn;
    this.flipped = flipped;
  }

  /** An endless rail through {@code point}, running {@code direction}, the heading left to the driver. */
  public static Rail through(Translation2d point, Rotation2d direction) {
    return new Rail(point, direction, null, Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY,
        Double.POSITIVE_INFINITY, true);
  }

  /**
   * A rail from one spot on the field to another: through {@code from}, pointing at {@code to}, ending at
   * both. Handy when the two ends are known: drive the robot to each, read the poses, and paste them in.
   */
  public static Rail between(Translation2d from, Translation2d to) {
    Translation2d run = to.minus(from);
    if (run.getNorm() < 1e-9) {
      throw new IllegalArgumentException("the two spots are the same");
    }
    return new Rail(from, new Rotation2d(run.getX(), run.getY()), null, 0.0, run.getNorm(),
        Double.POSITIVE_INFINITY, true);
  }

  /** Also hold this heading. */
  public Rail withHeading(Rotation2d newHeading) {
    return new Rail(point, direction, newHeading, startMeters, endMeters, pullIn, flipped);
  }

  /**
   * Stop at these distances along the rail from its point, like the ends of a platform. The distances are
   * measured the way the rail runs.
   */
  public Rail withEnds(double newStartMeters, double newEndMeters) {
    return new Rail(point, direction, heading, newStartMeters, newEndMeters, pullIn, flipped);
  }

  /**
   * Pulls the robot onto the line at no more than this share of the driver's speed along the rail: at 0.5 the
   * robot slides on at 27°, and joins the line (how far off ÷ 0.5) further along, so the driver chooses where
   * it joins by when they press the button. Without it the rail pulls as fast as the robot can. A feel number:
   * set it with a driver on the robot.
   */
  public Rail withPullIn(double shareOfDriverSpeed) {
    if (!(shareOfDriverSpeed > 0.0)) {
      throw new IllegalArgumentException("the pull-in share must be more than 0");
    }
    return new Rail(point, direction, heading, startMeters, endMeters, shareOfDriverSpeed, flipped);
  }

  /** This rail is where it is on either alliance: don't turn it for red. */
  public Rail asWritten() {
    return new Rail(point, direction, heading, startMeters, endMeters, pullIn, false);
  }

  /** A point on the rail, as written. */
  public Translation2d point() {
    return point;
  }

  /** Which way the rail runs, as written. */
  public Rotation2d direction() {
    return direction;
  }

  /** The heading it holds, as written; empty when the driver turns. */
  public Optional<Rotation2d> heading() {
    return Optional.ofNullable(heading);
  }

  /** The rail's near end, a distance along it from its point (minus infinity for none). */
  public double startMeters() {
    return startMeters;
  }

  /** The rail's far end, a distance along it from its point (infinity for none). */
  public double endMeters() {
    return endMeters;
  }

  /** The pull-in share (infinity: as fast as the robot can). */
  public double pullIn() {
    return pullIn;
  }

  /**
   * The line the follower drives, in the frame the robot's pose is in: turned with {@code frame} on red unless
   * it is {@link #asWritten}. A line flips like a pose (the point moves, the direction turns); distances along
   * it keep their meaning, so the ends stay as they are.
   */
  frc.team5712.path.follow.Rail line(Myelin myelin, FieldFrame frame) {
    Translation2d p = point;
    Rotation2d d = direction;
    Rotation2d h = heading;
    if (flipped && frame != FieldFrame.BLUE) {
      Pose2d turned = myelin.poseOut(frame.fromBlue(myelin.poseIn(new Pose2d(point, direction))));
      p = turned.getTranslation();
      d = turned.getRotation();
      if (heading != null) {
        Pose there = frame.fromBlue(myelin.poseIn(new Pose2d(point, heading)));
        h = myelin.poseOut(there).getRotation();
      }
    }
    return new frc.team5712.path.follow.Rail(p.getX(), p.getY(), d.getRadians(),
        h == null ? Double.NaN : h.getRadians(), startMeters, endMeters, pullIn);
  }
}
