package frc.team5712.path.follow;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.team5712.path.core.FieldFrame;
import frc.team5712.path.core.FieldSpeeds;
import frc.team5712.path.core.Path;
import frc.team5712.path.core.PathSample;
import frc.team5712.path.core.Pose;
import frc.team5712.path.core.RobotConfig;
import frc.team5712.path.tools.FixturePaths;
import java.util.Optional;
import java.util.Random;
import org.junit.jupiter.api.Test;

/**
 * The hold at the goal ({@link PathFollower#HOLD_SHARE_OF_TOLERANCE}): once the finish has stopped on the goal it
 * leaves the robot alone until the error passes the hold, then drives back in.
 */
class FinishHoldTest {
  static final RobotConfig ROBOT = RobotConfig.DEFAULT;
  static final double DT = 0.02;
  static final double NOISE_METERS = 0.002; // SimDrive's pose noise, per axis
  static final double NOISE_RADIANS = Math.toRadians(0.1);

  /** A follower on the straight path, its finish shut by a gate, and a plant. */
  static final class Rig {
    final Path path = Path.build(FixturePaths.straight(), ROBOT);
    final PathSample end = path.sample(path.lengthMeters());
    final boolean[] gate = {false};
    final Pose[] movingGoal = {null};
    final PathFollower follower;
    final KinematicPlant plant;
    final Random noise = new Random(5);
    double noiseMeters;
    double noiseRadians;
    double t;
    FieldSpeeds last = new FieldSpeeds(0, 0, 0);

    Rig(FollowerConfig cfg) {
      follower = new PathFollower(path, cfg).finishWhen(() -> gate[0]).bindGoal(() -> Optional.ofNullable(movingGoal[0]));
      PathSample start = path.sample(0);
      plant = new KinematicPlant(new Pose(start.xMeters(), start.yMeters(), start.headingRadians()), new FieldSpeeds(0, 0, 0));
      follower.start(0, plant.pose(), plant.velocity(), FieldFrame.BLUE);
    }

    Pose seen() {
      return new Pose(plant.x + noiseMeters * noise.nextGaussian(), plant.y + noiseMeters * noise.nextGaussian(),
          plant.heading + noiseRadians * noise.nextGaussian());
    }

    void step() {
      t += DT;
      last = follower.step(t, seen(), plant.velocity());
      plant.step(last, DT);
    }

    void runFor(double seconds) {
      double until = t + seconds;
      while (t < until - 1e-9 && !follower.isFinished()) {
        step();
      }
    }

    double offGoal() {
      return Math.hypot(plant.x - end.xMeters(), plant.y - end.yMeters());
    }

    boolean asking() {
      return Math.hypot(last.vxMetersPerSecond(), last.vyMetersPerSecond()) > 1e-9 || Math.abs(last.omegaRadPerSec()) > 1e-9;
    }
  }

  static FollowerConfig cfg() {
    return FollowerConfig.defaults(ROBOT);
  }

  /** On the goal with a pose that wobbles 2 mm, the finish no longer chases the wobble (it did on 37 % of loops). */
  @Test
  void standingOnTheGoalItIgnoresThePoseNoise() {
    Rig r = new Rig(cfg());
    r.runFor(4.0);
    assertEquals(PathFollower.Phase.TERMINAL, r.follower.phase());
    r.noiseMeters = NOISE_METERS;
    r.noiseRadians = NOISE_RADIANS;
    int asking = 0;
    int loops = 0;
    while (loops < 1500) {
      r.step();
      loops++;
      asking += r.asking() ? 1 : 0;
    }
    assertTrue(asking <= loops / 200, "asked for motion on " + asking + " of " + loops + " loops");
    assertTrue(r.offGoal() < 0.5 * cfg().positionToleranceMeters());
  }

  /** A nudge smaller than the hold is left alone: the robot stays where it was put, and nothing is asked for. */
  @Test
  void aNudgeInsideTheHoldIsLeftAlone() {
    Rig r = new Rig(cfg());
    r.runFor(4.0);
    r.plant.displace(0, 0.008);
    r.runFor(1.0);
    assertEquals(0.008, r.offGoal(), 0.002);
    assertTrue(!r.asking());
  }

  /** Pushed past the hold, it drives back in, to within the stop deadband, and holds again. */
  @Test
  void aShovePastTheHoldIsCorrected() {
    Rig r = new Rig(cfg());
    r.runFor(4.0);
    r.plant.displace(0.0, 0.015);
    r.runFor(1.0);
    assertTrue(r.offGoal() < PathFollower.STOP_DEADBAND_METERS + 5e-4, "back within the deadband: " + r.offGoal());
    assertTrue(!r.asking());
  }

  /** The same for heading: a turn smaller than the hold is left, a larger one corrected. */
  @Test
  void headingHoldsTheSameWay() {
    Rig r = new Rig(cfg());
    r.runFor(4.0);
    r.plant.heading += Math.toRadians(0.4); // inside the 0.5° hold
    r.runFor(1.0);
    assertEquals(Math.toRadians(0.4), r.plant.heading - r.end.headingRadians(), Math.toRadians(0.05));
    r.plant.heading += Math.toRadians(0.4); // 0.8°: past it
    r.runFor(1.0);
    assertTrue(Math.abs(r.plant.heading - r.end.headingRadians()) < PathFollower.HEADING_DEADBAND_RADIANS + 1e-4);
  }

  /** The hold sits inside the tolerance, so a robot holding the goal finishes, and finishes on it, noise or not. */
  @Test
  void aHoldingRobotStillFinishesInsideTheTolerance() {
    for (double tolerance : new double[] {0.004, 0.01, 0.02, 0.05}) {
      Rig r = new Rig(cfg().toBuilder().positionToleranceMeters(tolerance).build());
      r.noiseMeters = tolerance >= 0.01 ? NOISE_METERS : 0.0;
      r.noiseRadians = NOISE_RADIANS;
      r.runFor(4.0);
      r.gate[0] = true;
      r.runFor(4.0);
      assertTrue(r.follower.isFinished(), "finished at tolerance " + tolerance);
      assertTrue(r.offGoal() < tolerance, "inside tolerance " + tolerance + ": " + r.offGoal());
    }
  }

  /** A restart forgets the hold: a robot left inside the old hold is driven onto the goal again. */
  @Test
  void aRestartForgetsTheHold() {
    Rig r = new Rig(cfg());
    r.runFor(4.0);
    r.plant.displace(0, 0.008);
    r.runFor(0.5);
    assertTrue(r.offGoal() > 0.006, "holding the nudge");
    r.follower.cancel();
    r.follower.start(r.t, r.plant.pose(), r.plant.velocity(), FieldFrame.BLUE);
    r.runFor(1.0);
    assertEquals(PathFollower.Phase.TERMINAL, r.follower.phase());
    assertTrue(r.offGoal() < PathFollower.STOP_DEADBAND_METERS + 5e-4, "driven back on: " + r.offGoal());
  }

  /**
   * DriveToTag: the robot stops on the map's guess, the camera's estimate then firms up a few millimetres over,
   * and the gate opens. The hold was on the old goal; the robot drives to the new one.
   */
  @Test
  void aGoalRefinedWhileHoldingIsDrivenTo() {
    for (double by : new double[] {0.004, 0.008}) {
      Rig r = new Rig(cfg());
      r.runFor(4.0);
      Pose refined = new Pose(r.end.xMeters(), r.end.yMeters() + by, r.end.headingRadians());
      r.movingGoal[0] = refined;
      r.runFor(1.0);
      r.gate[0] = true;
      r.runFor(2.0);
      assertTrue(r.follower.isFinished());
      double off = Math.hypot(r.plant.x - refined.xMeters(), r.plant.y - refined.yMeters());
      assertTrue(off < PathFollower.STOP_DEADBAND_METERS + 5e-4,
          by * 1000 + " mm refinement: finished " + off * 1000 + " mm off it");
    }
  }

  /** A goal creeping at 2 cm/s is followed as closely as without the hold (it lagged up to 10 mm with it). */
  @Test
  void aCreepingGoalIsFollowedClosely() {
    Rig r = new Rig(cfg());
    r.runFor(4.0);
    double t0 = r.t;
    double worst = 0;
    while (r.t < t0 + 3.0) {
      r.movingGoal[0] = new Pose(r.end.xMeters(), r.end.yMeters() + 0.02 * (r.t - t0), r.end.headingRadians());
      r.step();
      if (r.t > t0 + 0.5) {
        worst = Math.max(worst, Math.hypot(r.plant.x - r.movingGoal[0].xMeters(), r.plant.y - r.movingGoal[0].yMeters()));
      }
    }
    assertTrue(worst < 0.005, "lagged " + worst * 1000 + " mm");
  }

  /** A loose tolerance doesn't widen the hold past HOLD_MAX_METERS: a 2 cm shove is still corrected at 10 cm. */
  @Test
  void aLooseToleranceStillCorrectsAShove() {
    Rig r = new Rig(cfg().toBuilder().positionToleranceMeters(0.10).headingToleranceRadians(Math.toRadians(5)).build());
    r.runFor(4.0);
    r.plant.displace(0, 0.02);
    r.plant.heading += Math.toRadians(2);
    r.runFor(1.0);
    assertTrue(r.offGoal() < PathFollower.STOP_DEADBAND_METERS + 5e-4, "back on: " + r.offGoal());
    assertTrue(Math.abs(r.plant.heading - r.end.headingRadians()) < PathFollower.HEADING_DEADBAND_RADIANS + 1e-4);
  }
}
