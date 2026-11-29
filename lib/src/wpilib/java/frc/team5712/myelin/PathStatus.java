package frc.team5712.myelin;

import org.wpilib.math.geometry.Pose2d;

/**
 * One loop of a running path, as numbers: what the library publishes under {@code /Telemetry/Path/<name>/},
 * handed to robot code so it can log them its own way ({@link Myelin#withStatusListener}), e.g. as
 * AdvantageKit outputs that a replay regenerates.
 *
 * @param path the running path's name
 * @param phase the follower's phase: IDLE, TRACKING, TERMINAL, FINISHED or CANCELLED
 * @param progressMeters how far along the path the robot is
 * @param remainingMeters how far is left
 * @param crossTrackMeters how far off the path, to its left
 * @param alongTrackMeters how far ahead of the plan's schedule
 * @param headingErrorRadians the planned heading less the measured one
 * @param metersPerSecond the measured speed
 * @param plannedMetersPerSecond the plan's speed here
 * @param omegaRadPerSec the measured turn rate
 * @param plannedOmegaRadPerSec the plan's turn rate here
 * @param elapsedSeconds since the path started
 * @param reference the pose the follower is steering to, in the field frame the robot's pose is in
 * @param goal the path's end (a moving goal's latest), in the same frame
 */
public record PathStatus(
    String path,
    String phase,
    double progressMeters,
    double remainingMeters,
    double crossTrackMeters,
    double alongTrackMeters,
    double headingErrorRadians,
    double metersPerSecond,
    double plannedMetersPerSecond,
    double omegaRadPerSec,
    double plannedOmegaRadPerSec,
    double elapsedSeconds,
    Pose2d reference,
    Pose2d goal) {}
