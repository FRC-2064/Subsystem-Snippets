package frc.robot.auto;

import static frc.robot.auto.AutoConstants.Gains.*;
import static frc.robot.auto.AutoConstants.Path.*;
import static org.wpilib.units.Units.*;

import choreo.Choreo;
import choreo.trajectory.EventMarker;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import frc.robot.lib.AllianceFlip;
import frc.robot.subsystems.driveSubsystem.Drive;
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
 * Choreo gives us a pose and velocity for each point in time. We use the velocity to drive the path
 * and the difference between poses to correct for where we actually ended up.
 */
public final class ChoreoFollower {
    private static final Map<String, Trajectory<SwerveSample>> CACHE = new HashMap<>();

    private ChoreoFollower() {}

    /**
     * Loads (and caches) a Choreo swerve trajectory from {@code
     * src/main/deploy/choreo/<name>.traj}.
     */
    public static Optional<Trajectory<SwerveSample>> load(String trajectoryName) {
        var cached = CACHE.get(trajectoryName);
        if (cached != null) {
            return Optional.of(cached);
        }
        var loaded = Choreo.<SwerveSample>loadTrajectory(trajectoryName);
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
        return drive.run(
                        coroutine ->
                                load(trajectoryName)
                                        .flatMap(
                                                traj ->
                                                        traj.getInitialPose(
                                                                AllianceFlip.shouldFlip()))
                                        .ifPresent(
                                                startPose -> {
                                                    drive.resetPose(startPose);
                                                    Logger.recordOutput(
                                                            "Auto/InitialPose", startPose);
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
     * @param trajectoryName file name inside {@code src/main/deploy/choreo/} (without {@code
     *     .traj})
     * @param eventMarkers map of Choreo event marker names to Commands v3 suppliers (forked once
     *     when the trajectory passes each marker's timestamp)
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
        return drive.run(
                        coroutine -> {
                            var loaded = load(trajectoryName);
                            if (loaded.isEmpty()) {
                                DriverStationErrors.reportError(
                                        "Choreo trajectory not found: " + trajectoryName, false);
                                return;
                            }
                            followLoop(
                                    drive,
                                    loaded.get(),
                                    eventMarkers,
                                    resetOdometry,
                                    stopAtEnd,
                                    coroutine);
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
        return drive.run(
                        coroutine -> {
                            var loaded = loadSplit(trajectoryName, splitIndex);
                            if (loaded.isEmpty()) {
                                DriverStationErrors.reportError(
                                        "Choreo trajectory split not found: "
                                                + trajectoryName
                                                + "["
                                                + splitIndex
                                                + "]",
                                        false);
                                return;
                            }
                            followLoop(
                                    drive,
                                    loaded.get(),
                                    eventMarkers,
                                    resetOdometry,
                                    stopAtEnd,
                                    coroutine);
                        })
                .named("Choreo Follow: " + trajectoryName + "[" + splitIndex + "]");
    }

    // PATH FOLLOWING

    private static void followLoop(
            Drive drive,
            Trajectory<SwerveSample> trajectory,
            Map<String, Supplier<Command>> eventMarkers,
            boolean resetOdometry,
            boolean stopAtEnd,
            org.wpilib.command3.Coroutine coroutine) {
        var flip = AllianceFlip.shouldFlip();
        var activeTraj = flip ? trajectory.flipped() : trajectory;

        if (resetOdometry) {
            activeTraj
                    .getInitialPose(false)
                    .ifPresent(
                            startPose -> {
                                drive.resetPose(startPose);
                                Logger.recordOutput("Auto/InitialPose", startPose);
                            });
        }

        var fieldVelocityRequest =
                new SwerveRequest.ApplyFieldVelocity()
                        .withForwardPerspective(ForwardPerspectiveValue.BlueAlliance)
                        .withDriveRequestType(DriveRequestType.Velocity);

        var xPid = new PIDController(TRANSLATION_P, TRANSLATION_I, TRANSLATION_D);
        var yPid = new PIDController(TRANSLATION_P, TRANSLATION_I, TRANSLATION_D);
        var headingPid = new PIDController(HEADING_P, HEADING_I, HEADING_D);
        // Turning from 179 degrees to -179 degrees should only take two degrees.
        headingPid.enableContinuousInput(-Math.PI, Math.PI);

        // Choreo timestamps are in seconds from the start of this path.
        var sortedMarkers =
                activeTraj.events().stream()
                        .filter(m -> m.timestamp >= 0.0 && eventMarkers.containsKey(m.event))
                        .sorted(Comparator.comparingDouble(m -> m.timestamp))
                        .toList();
        var nextMarkerIdx = 0;

        Logger.recordOutput("Auto/TrajectoryName", activeTraj.name());
        Logger.recordOutput("Auto/TrajectoryPoses", activeTraj.getPoses());

        var totalTime = activeTraj.getTotalTime();
        var settleMaxTime = totalTime + (stopAtEnd ? SETTLE_TIMEOUT.in(Seconds) : 0.0);
        var posTol = FINAL_TRANSLATION_TOLERANCE.in(Meters);
        var rotTol = FINAL_HEADING_TOLERANCE.in(Radians);
        var startTime = Timer.getTimestamp();

        try {
            while (true) {
                var elapsed = Timer.getTimestamp() - startTime;

                nextMarkerIdx =
                        dispatchReadyMarkers(
                                sortedMarkers, nextMarkerIdx, elapsed, eventMarkers, coroutine);

                var sampleOpt = activeTraj.sampleAt(Math.min(elapsed, totalTime), false);
                if (sampleOpt.isEmpty()) {
                    break;
                }
                var sample = sampleOpt.get();
                var pose = drive.getPose();
                var targetPose = sample.getPose();

                var transError = pose.getTranslation().getDistance(targetPose.getTranslation());
                var headingErrorRad =
                        Math.abs(
                                MathUtil.angleModulus(
                                        sample.heading - pose.getRotation().getRadians()));

                Logger.recordOutput("Auto/TargetPose", targetPose);
                Logger.recordOutputMeasure(
                        "Auto/TranslationError", Inches.of(Meters.of(transError).in(Inches)));
                Logger.recordOutput("Auto/HeadingErrorDeg", Math.toDegrees(headingErrorRad));

                if (elapsed >= totalTime) {
                    if (!stopAtEnd
                            || elapsed >= settleMaxTime
                            || (transError <= posTol && headingErrorRad <= rotTol)) {
                        break;
                    }
                }

                // Once the path ends, only correct the remaining error.
                var vx =
                        (elapsed < totalTime ? sample.vx : 0.0)
                                + xPid.calculate(pose.getX(), sample.x);
                var vy =
                        (elapsed < totalTime ? sample.vy : 0.0)
                                + yPid.calculate(pose.getY(), sample.y);
                var omega =
                        (elapsed < totalTime ? sample.omega : 0.0)
                                + headingPid.calculate(
                                        pose.getRotation().getRadians(), sample.heading);

                var request =
                        fieldVelocityRequest.withVelocity(new ChassisVelocities(vx, vy, omega));
                if (USE_WHEEL_FORCE_FEEDFORWARDS && elapsed < totalTime) {
                    request =
                            request.withWheelForceFeedforwardsX(sample.moduleForcesX())
                                    .withWheelForceFeedforwardsY(sample.moduleForcesY());
                } else {
                    request =
                            request.withWheelForceFeedforwardsX(new double[] {0.0, 0.0, 0.0, 0.0})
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
            var markerName = sortedMarkers.get(nextMarkerIdx).event;
            var factory = eventMarkers.get(markerName);
            if (factory != null) {
                Logger.recordOutput("Auto/LastEventMarker", markerName);
                coroutine.fork(factory.get());
            }
            nextMarkerIdx++;
        }
        return nextMarkerIdx;
    }
}
