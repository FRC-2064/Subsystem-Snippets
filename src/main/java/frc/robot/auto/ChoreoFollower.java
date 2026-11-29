package frc.robot.auto;

import static frc.robot.auto.AutoConstants.*;
import static org.wpilib.units.Units.*;

import choreo.Choreo;
import choreo.trajectory.EventMarker;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import frc.robot.lib.AllianceFlip;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.VisionCommands;
import frc.robot.subsystems.vision.VisionConstants.TagOffset;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;

/**
 * Pure Commands v3 Choreo trajectory follower for CTRE swerve.
 *
 * <p>ChoreoLib's built-in {@code AutoFactory} still targets Commands v2, whereas {@link
 * Choreo#loadTrajectory} and {@link Trajectory}/{@link SwerveSample} are scheduler-agnostic. This
 * class loads real Choreo {@code .traj} files from {@code src/main/deploy/choreo/}, flips them
 * automatically for the red alliance, applies closed-loop X/Y/heading tracking plus Choreo wheel
 * force feedforwards, forks bound {@link EventMarker} commands on the Commands v3 coroutine, logs
 * full diagnostics to AdvantageKit, and supports seamless handoff to {@link VisionCommands}.
 */
public final class ChoreoFollower {
  private static final Map<String, Trajectory<SwerveSample>> CACHE = new HashMap<>();

  private ChoreoFollower() {}

  /**
   * Loads (and caches) a Choreo swerve trajectory from {@code src/main/deploy/choreo/<name>.traj}.
   */
  public static Optional<Trajectory<SwerveSample>> load(String trajectoryName) {
    Trajectory<SwerveSample> cached = CACHE.get(trajectoryName);
    if (cached != null) {
      return Optional.of(cached);
    }
    Optional<Trajectory<SwerveSample>> loaded = Choreo.loadTrajectory(trajectoryName);
    loaded.ifPresent(traj -> CACHE.put(trajectoryName, traj));
    return loaded;
  }

  /** Loads one split segment from a multi-split Choreo {@code .traj} file. */
  public static Optional<Trajectory<SwerveSample>> loadSplit(
      String trajectoryName, int splitIndex) {
    return load(trajectoryName).flatMap(traj -> traj.getSplit(splitIndex));
  }

  /**
   * Resets drivetrain odometry to the trajectory's initial pose (alliance-flipped for red). Run
   * once at the start of an autonomous routine before following the first trajectory.
   */
  public static Command resetOdometryToStart(Drive drive, String trajectoryName) {
    return drive
        .run(
            coroutine ->
                load(trajectoryName)
                    .flatMap(traj -> traj.getInitialPose(AllianceFlip.shouldFlip()))
                    .ifPresent(
                        startPose -> {
                          drive.resetPose(startPose);
                          Logger.recordOutput("Auto/InitialPose", startPose);
                        }))
        .named("Reset Odometry: " + trajectoryName);
  }

  /** Follows a Choreo trajectory by name with no event markers and stops cleanly at the end. */
  public static Command follow(Drive drive, String trajectoryName) {
    return follow(drive, trajectoryName, Map.of(), false, true);
  }

  /**
   * Follows a Choreo trajectory by name, firing bound event-marker commands at their timestamps.
   *
   * @param drive drivetrain mechanism
   * @param trajectoryName file name inside {@code src/main/deploy/choreo/} (without {@code .traj})
   * @param eventMarkers map of Choreo event marker names to Commands v3 suppliers (forked once when
   *     the trajectory passes each marker's timestamp)
   * @param resetOdometry if true, resets odometry to the trajectory's start pose before moving
   * @param stopAtEnd if true, settles briefly at the final pose and zeroes wheel speeds on exit;
   *     set false when chaining directly into another trajectory or a vision lineup
   */
  public static Command follow(
      Drive drive,
      String trajectoryName,
      Map<String, Supplier<Command>> eventMarkers,
      boolean resetOdometry,
      boolean stopAtEnd) {
    return drive
        .run(
            coroutine -> {
              Optional<Trajectory<SwerveSample>> loaded = load(trajectoryName);
              if (loaded.isEmpty()) {
                DriverStationErrors.reportError(
                    "Choreo trajectory not found: " + trajectoryName, false);
                return;
              }
              followLoop(drive, loaded.get(), eventMarkers, resetOdometry, stopAtEnd, coroutine);
            })
        .named("Choreo Follow: " + trajectoryName);
  }

  /** Follows a single split of a Choreo trajectory. */
  public static Command followSplit(
      Drive drive,
      String trajectoryName,
      int splitIndex,
      Map<String, Supplier<Command>> eventMarkers,
      boolean resetOdometry,
      boolean stopAtEnd) {
    return drive
        .run(
            coroutine -> {
              Optional<Trajectory<SwerveSample>> loaded = loadSplit(trajectoryName, splitIndex);
              if (loaded.isEmpty()) {
                DriverStationErrors.reportError(
                    "Choreo trajectory split not found: " + trajectoryName + "[" + splitIndex + "]",
                    false);
                return;
              }
              followLoop(drive, loaded.get(), eventMarkers, resetOdometry, stopAtEnd, coroutine);
            })
        .named("Choreo Follow: " + trajectoryName + "[" + splitIndex + "]");
  }

  /**
   * Standard competition auto handoff: follows a Choreo path quickly without stopping at the end,
   * then hands off seamlessly to {@link VisionCommands#alignToTagPose} for sub-inch tag lineup.
   */
  public static Command followThenAlignToTag(
      Drive drive,
      String trajectoryName,
      int tagId,
      TagOffset offset,
      Map<String, Supplier<Command>> eventMarkers,
      boolean resetOdometry) {
    return Command.sequence(
            follow(drive, trajectoryName, eventMarkers, resetOdometry, false),
            VisionCommands.alignToTagPose(drive, tagId, offset))
        .named("Choreo + Vision Align: " + trajectoryName + " -> Tag " + tagId);
  }

  private static void followLoop(
      Drive drive,
      Trajectory<SwerveSample> trajectory,
      Map<String, Supplier<Command>> eventMarkers,
      boolean resetOdometry,
      boolean stopAtEnd,
      org.wpilib.command3.Coroutine coroutine) {
    boolean flip = AllianceFlip.shouldFlip();
    Trajectory<SwerveSample> activeTraj = flip ? trajectory.flipped() : trajectory;

    if (resetOdometry) {
      activeTraj
          .getInitialPose(false)
          .ifPresent(
              startPose -> {
                drive.resetPose(startPose);
                Logger.recordOutput("Auto/InitialPose", startPose);
              });
    }

    SwerveRequest.ApplyFieldVelocity fieldVelocityRequest =
        new SwerveRequest.ApplyFieldVelocity()
            .withForwardPerspective(ForwardPerspectiveValue.BlueAlliance)
            .withDriveRequestType(DriveRequestType.Velocity);

    PIDController xPid = new PIDController(TRANSLATION_KP, TRANSLATION_KI, TRANSLATION_KD);
    PIDController yPid = new PIDController(TRANSLATION_KP, TRANSLATION_KI, TRANSLATION_KD);
    PIDController headingPid = new PIDController(HEADING_KP, HEADING_KI, HEADING_KD);
    headingPid.enableContinuousInput(-Math.PI, Math.PI);

    List<EventMarker> sortedMarkers =
        activeTraj.events().stream()
            .filter(m -> m.timestamp >= 0.0 && eventMarkers.containsKey(m.event))
            .sorted(Comparator.comparingDouble(m -> m.timestamp))
            .toList();
    int nextMarkerIdx = 0;

    Logger.recordOutput("Auto/TrajectoryName", activeTraj.name());
    Logger.recordOutput("Auto/TrajectoryPoses", activeTraj.getPoses());

    double totalTime = activeTraj.getTotalTime();
    double settleMaxTime = totalTime + (stopAtEnd ? SETTLE_TIMEOUT.in(Seconds) : 0.0);
    double posTol = FINAL_TRANSLATION_TOLERANCE.in(Meters);
    double rotTol = FINAL_HEADING_TOLERANCE.in(Radians);
    double startTime = Timer.getTimestamp();

    try {
      while (true) {
        double elapsed = Timer.getTimestamp() - startTime;

        nextMarkerIdx =
            dispatchReadyMarkers(sortedMarkers, nextMarkerIdx, elapsed, eventMarkers, coroutine);

        Optional<SwerveSample> sampleOpt = activeTraj.sampleAt(Math.min(elapsed, totalTime), false);
        if (sampleOpt.isEmpty()) {
          break;
        }
        SwerveSample sample = sampleOpt.get();
        Pose2d pose = drive.getPose();
        Pose2d targetPose = sample.getPose();

        double transError = pose.getTranslation().getDistance(targetPose.getTranslation());
        double headingErrorRad =
            Math.abs(MathUtil.angleModulus(sample.heading - pose.getRotation().getRadians()));

        Logger.recordOutput("Auto/TargetPose", targetPose);
        Logger.recordOutput("Auto/TranslationErrorMeters", transError);
        Logger.recordOutput("Auto/HeadingErrorDeg", Math.toDegrees(headingErrorRad));

        if (elapsed >= totalTime) {
          if (!stopAtEnd
              || elapsed >= settleMaxTime
              || (transError <= posTol && headingErrorRad <= rotTol)) {
            break;
          }
        }

        double vx = (elapsed < totalTime ? sample.vx : 0.0) + xPid.calculate(pose.getX(), sample.x);
        double vy = (elapsed < totalTime ? sample.vy : 0.0) + yPid.calculate(pose.getY(), sample.y);
        double omega =
            (elapsed < totalTime ? sample.omega : 0.0)
                + headingPid.calculate(pose.getRotation().getRadians(), sample.heading);

        var request = fieldVelocityRequest.withVelocity(new ChassisVelocities(vx, vy, omega));
        if (USE_WHEEL_FORCE_FEEDFORWARDS && elapsed < totalTime) {
          request =
              request
                  .withWheelForceFeedforwardsX(sample.moduleForcesX())
                  .withWheelForceFeedforwardsY(sample.moduleForcesY());
        } else {
          request =
              request
                  .withWheelForceFeedforwardsX(new double[] {0.0, 0.0, 0.0, 0.0})
                  .withWheelForceFeedforwardsY(new double[] {0.0, 0.0, 0.0, 0.0});
        }
        drive.setControl(request);
        coroutine.yield();
      }
    } finally {
      if (stopAtEnd) {
        drive.setControl(
            fieldVelocityRequest
                .withVelocity(new ChassisVelocities())
                .withWheelForceFeedforwardsX(new double[] {0.0, 0.0, 0.0, 0.0})
                .withWheelForceFeedforwardsY(new double[] {0.0, 0.0, 0.0, 0.0}));
      }
      Logger.recordOutput("Auto/TrajectoryPoses", new Pose2d[0]);
    }
  }

  @SuppressWarnings("WPILib.CoroutineYieldInLoop")
  private static int dispatchReadyMarkers(
      List<EventMarker> sortedMarkers,
      int nextMarkerIdx,
      double elapsed,
      Map<String, Supplier<Command>> eventMarkers,
      org.wpilib.command3.Coroutine coroutine) {
    while (nextMarkerIdx < sortedMarkers.size()
        && elapsed >= sortedMarkers.get(nextMarkerIdx).timestamp) {
      String markerName = sortedMarkers.get(nextMarkerIdx).event;
      Supplier<Command> factory = eventMarkers.get(markerName);
      if (factory != null) {
        Logger.recordOutput("Auto/LastEventMarker", markerName);
        coroutine.fork(factory.get());
      }
      nextMarkerIdx++;
    }
    return nextMarkerIdx;
  }
}
