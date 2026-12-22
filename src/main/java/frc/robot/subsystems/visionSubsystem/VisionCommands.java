package frc.robot.subsystems.visionSubsystem;

import static frc.robot.subsystems.driveSubsystem.DriveConstants.Control.*;
import static frc.robot.subsystems.visionSubsystem.VisionConstants.Aiming.*;
import static frc.robot.subsystems.visionSubsystem.VisionConstants.Alignment.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.ctre.phoenix6.swerve.SwerveRequest.TargetDirectionPerspectiveValue;
import frc.robot.Constants;
import frc.robot.subsystems.driveSubsystem.Drive;
import frc.robot.subsystems.visionSubsystem.VisionConstants.TagOffset;
import java.util.function.DoubleSupplier;
import java.util.function.DoubleUnaryOperator;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Trigger;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Distance;

/**
 * While we're aiming, the driver can still translate. When we line up, we take over all three axes.
 */
public final class VisionCommands {
    private final Drive drive;
    private final Vision vision;
    private final DoubleSupplier forward;
    private final DoubleSupplier left;

    public VisionCommands(Drive drive, Vision vision, DoubleSupplier forward, DoubleSupplier left) {
        this.drive = drive;
        this.vision = vision;
        this.forward = forward;
        this.left = left;
    }

    // BINDINGS

    public void bindAimAtTag(Trigger button, int id) {
        button.whileTrue(aimAtTag(drive, id, forward, left));
    }

    public void bindLiveAim(Trigger button, int id) {
        button.whileTrue(visualServoAimAtTag(drive, vision, id, Rotation2d.ZERO, forward, left));
    }

    public void bindMovingAim(
            Trigger button, Supplier<Translation2d> target, DoubleUnaryOperator flightTimeSeconds) {
        button.whileTrue(
                aimAtTargetOnTheMove(
                        drive, target, flightTimeSeconds, Rotation2d.ZERO, forward, left));
    }

    public void bindApproach(Trigger button, int id, Distance standoff) {
        button.whileTrue(approachTagToDistance(drive, id, standoff, Rotation2d.ZERO));
    }

    public void bindLineup(Trigger button, TagOffset offset) {
        button.whileTrue(alignToNearestTag(drive, vision, offset));
    }

    public void bindSeed(Trigger button) {
        button.onTrue(seedOdometryFromVision(drive, vision));
    }

    // ODOMETRY SEEDING

    /**
     * One-shot command that snaps drivetrain odometry to the latest accepted vision pose if it was
     * seen within the last 0.5 seconds. Useful before a match or after heavy wheel slip.
     */
    public static Command seedOdometryFromVision(Drive drive, Vision vision) {
        return drive.run(
                        coroutine -> {
                            var pose = vision.getLatestAcceptedPose(0.5);
                            if (pose.isEmpty()) {
                                return;
                            }
                            drive.resetPose(pose.get());
                            Logger.recordOutput("VisionCommands/SeededPose", pose.get());
                        })
                .named("Seed Odometry From Vision");
    }

    // AIMING AT A TAG

    /**
     * Keeps driver translation while locking the front of the robot onto an AprilTag's field pose.
     * Runs until canceled and still tracks even if the tag is briefly blocked.
     */
    public static Command aimAtTag(
            Drive drive, int tagId, DoubleSupplier forward, DoubleSupplier left) {
        return aimAtTag(drive, tagId, Rotation2d.ZERO, forward, left);
    }

    /**
     * Keeps driver translation while locking onto an AprilTag's field pose with a heading offset
     * (for example {@code Rotation2d.PI} for a rear-facing shooter or intake). Runs until canceled.
     */
    public static Command aimAtTag(
            Drive drive,
            int tagId,
            Rotation2d headingOffset,
            DoubleSupplier forward,
            DoubleSupplier left) {
        var tagPose = Constants.FIELD.getTagPose(tagId);
        if (tagPose.isEmpty()) {
            return drive.idleCommand();
        }
        var tagXy = tagPose.get().toPose2d().getTranslation();
        return aimAtTargetOnTheMove(
                drive,
                () -> tagXy,
                distMeters -> 0.0,
                headingOffset,
                forward,
                left,
                "Aim At Tag " + tagId);
    }

    // VISUAL SERVOING

    /**
     * Turns the robot directly from live camera {@code tx} for one AprilTag while the driver
     * controls translation. Doesn't depend on global odometry and handles cameras mounted at an
     * angle (like rear/corner Lumas). Runs until canceled.
     */
    public static Command visualServoAimAtTag(
            Drive drive,
            Vision vision,
            int tagId,
            Rotation2d headingOffset,
            DoubleSupplier forward,
            DoubleSupplier left) {
        return drive.run(
                        coroutine -> {
                            var c =
                                    new SwerveRequest.FieldCentric()
                                            .withDeadband(MAX_SPEED.in(MetersPerSecond) * DEADBAND)
                                            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

                            var yawPid = new PIDController(VISUAL_SERVO_P, 0.0, VISUAL_SERVO_D);
                            yawPid.enableContinuousInput(-Math.PI, Math.PI);
                            yawPid.setTolerance(AIM_TOLERANCE.in(Radians));

                            vision.setPriorityTagId(tagId);
                            while (true) {
                                double vx = forward.getAsDouble() * MAX_SPEED.in(MetersPerSecond);
                                var vy = left.getAsDouble() * MAX_SPEED.in(MetersPerSecond);
                                var omega = 0.0;

                                var live = vision.getLiveTag(tagId);
                                var hasTag = live.isPresent();
                                if (hasTag) {
                                    var seen = live.get();
                                    // Camera +tx is to the right, so CCW bearing in camera
                                    // space is -tx. Add the camera mount yaw to put it in robot
                                    // space.
                                    double cameraYawRad = seen.robotToCamera().getRotation().getZ();
                                    double tagBearingRobotRad =
                                            cameraYawRad - seen.observation().tx().getRadians();
                                    double headingErrorRad =
                                            MathUtil.angleModulus(
                                                    tagBearingRobotRad
                                                            - headingOffset.getRadians());

                                    omega =
                                            Math.clamp(
                                                    yawPid.calculate(-headingErrorRad, 0.0),
                                                    -MAX_ANGULAR_RATE.in(RadiansPerSecond),
                                                    MAX_ANGULAR_RATE.in(RadiansPerSecond));
                                    Logger.recordOutput(
                                            "VisionCommands/VisualServoErrorDeg",
                                            Math.toDegrees(headingErrorRad));
                                    Logger.recordOutput(
                                            "VisionCommands/VisualServoCamera", seen.cameraName());
                                }
                                Logger.recordOutput("VisionCommands/VisualServoHasTag", hasTag);
                                Logger.recordOutput(
                                        "VisionCommands/VisualServoAimed",
                                        hasTag && yawPid.atSetpoint());

                                drive.setControl(
                                        c.withVelocityX(vx)
                                                .withVelocityY(vy)
                                                .withRotationalRate(omega));
                                coroutine.yield();
                            }
                        })
                .whenExited(vision::clearPriorityTagId)
                .named("Visual Servo Tag " + tagId);
    }

    // AIMING AT A FIELD TARGET

    /**
     * Aims a fixed-shooter chassis at a field target while the driver translates, adding bearing
     * rate feedforward so heading stays locked while strafing. Runs until canceled.
     */
    public static Command aimAtTarget(
            Drive drive,
            Supplier<Translation2d> targetSupplier,
            Rotation2d headingOffset,
            DoubleSupplier forward,
            DoubleSupplier left) {
        return aimAtTargetOnTheMove(
                drive,
                targetSupplier,
                distMeters -> 0.0,
                headingOffset,
                forward,
                left,
                "Aim At Target");
    }

    /**
     * Shoot-on-the-move chassis aim for a fixed shooter. Leads the target using {@code
     * timeOfFlightSeconds} (taking distance in meters) so shots land while translating. Runs until
     * canceled.
     */
    public static Command aimAtTargetOnTheMove(
            Drive drive,
            Supplier<Translation2d> targetSupplier,
            DoubleUnaryOperator timeOfFlightSeconds,
            Rotation2d headingOffset,
            DoubleSupplier forward,
            DoubleSupplier left) {
        return aimAtTargetOnTheMove(
                drive,
                targetSupplier,
                timeOfFlightSeconds,
                headingOffset,
                forward,
                left,
                "Aim At Target On The Move");
    }

    private static Command aimAtTargetOnTheMove(
            Drive drive,
            Supplier<Translation2d> targetSupplier,
            DoubleUnaryOperator timeOfFlightSeconds,
            Rotation2d headingOffset,
            DoubleSupplier forward,
            DoubleSupplier left,
            String name) {
        return drive.run(
                        coroutine -> {
                            var c =
                                    new SwerveRequest.FieldCentricFacingAngle()
                                            .withDeadband(MAX_SPEED.in(MetersPerSecond) * DEADBAND)
                                            .withForwardPerspective(
                                                    ForwardPerspectiveValue.OperatorPerspective)
                                            .withTargetDirectionPerspective(
                                                    TargetDirectionPerspectiveValue.BlueAlliance)
                                            .withHeadingPID(
                                                    AIM_HEADING_P, AIM_HEADING_I, AIM_HEADING_D)
                                            .withMaxAbsRotationalRate(MAX_ANGULAR_RATE)
                                            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
                            c.HeadingController.enableContinuousInput(-Math.PI, Math.PI);

                            while (true) {
                                var pose = drive.getPose();
                                var fieldVel = drive.getFieldVelocity();
                                var realTarget = targetSupplier.get();

                                // Iterate virtual target to lead the shot by projectile flight
                                // time.
                                var virtualTarget = realTarget;
                                for (int i = 0; i < 3; i++) {
                                    var dist = pose.getTranslation().getDistance(virtualTarget);
                                    double tof =
                                            Math.max(0.0, timeOfFlightSeconds.applyAsDouble(dist));
                                    virtualTarget =
                                            realTarget.minus(
                                                    new Translation2d(
                                                            fieldVel.vx * tof, fieldVel.vy * tof));
                                }

                                var toTarget = virtualTarget.minus(pose.getTranslation());
                                double distSq =
                                        toTarget.getX() * toTarget.getX()
                                                + toTarget.getY() * toTarget.getY();

                                var desiredHeading =
                                        toTarget.getAngle()
                                                .map(angle -> angle.plus(headingOffset))
                                                .orElse(pose.getRotation());

                                // Feedforward angular rate so heading keeps up when strafing past
                                // the target.
                                double bearingRateRadPerSec =
                                        distSq > 1e-2
                                                ? (toTarget.getX() * (-fieldVel.vy)
                                                                - toTarget.getY() * (-fieldVel.vx))
                                                        / distSq
                                                : 0.0;

                                double headingErrorDeg =
                                        Math.abs(
                                                desiredHeading
                                                        .minus(pose.getRotation())
                                                        .getDegrees());

                                Logger.recordOutput(
                                        "VisionCommands/AimVirtualTarget",
                                        new Pose2d(virtualTarget, desiredHeading));
                                Logger.recordOutput("VisionCommands/AimErrorDeg", headingErrorDeg);
                                Logger.recordOutput(
                                        "VisionCommands/Aimed",
                                        headingErrorDeg <= AIM_TOLERANCE.in(Degrees));

                                drive.setControl(
                                        c.withVelocityX(
                                                        forward.getAsDouble()
                                                                * MAX_SPEED.in(MetersPerSecond))
                                                .withVelocityY(
                                                        left.getAsDouble()
                                                                * MAX_SPEED.in(MetersPerSecond))
                                                .withTargetDirection(desiredHeading)
                                                .withTargetRateFeedforward(bearingRateRadPerSec));
                                coroutine.yield();
                            }
                        })
                .named(name);
    }

    // TAG STANDOFF APPROACH

    /**
     * Drives to a standoff radius around an AprilTag while facing it, ending once settled. The
     * approach angle is clamped to the front of the tag so the robot won't try to drive behind a
     * wall or structure.
     */
    public static Command approachTagToDistance(
            Drive drive, int tagId, Distance targetDistance, Rotation2d headingOffset) {
        return drive.run(
                        coroutine -> {
                            var tagPoseOpt = Constants.FIELD.getTagPose(tagId);
                            if (tagPoseOpt.isEmpty()) {
                                return;
                            }
                            var tagPose = tagPoseOpt.get().toPose2d();
                            var startPose = drive.getPose();

                            // Keep the goal within +/- 75 deg of the tag's front face.
                            var fromTag =
                                    startPose.getTranslation().minus(tagPose.getTranslation());
                            var approachAngle = fromTag.getAngle().orElse(tagPose.getRotation());
                            double relativeRad =
                                    Math.clamp(
                                            MathUtil.angleModulus(
                                                    approachAngle
                                                            .minus(tagPose.getRotation())
                                                            .getRadians()),
                                            Math.toRadians(-75.0),
                                            Math.toRadians(75.0));
                            var clampedDir =
                                    tagPose.getRotation().plus(Rotation2d.fromRadians(relativeRad));

                            var goalXy =
                                    tagPose.getTranslation()
                                            .plus(
                                                    new Translation2d(
                                                            targetDistance.in(Meters), clampedDir));
                            var goalHeading = clampedDir.plus(Rotation2d.PI).plus(headingOffset);
                            driveToPoseLoop(drive, new Pose2d(goalXy, goalHeading), coroutine);
                        })
                .whenExited(drive::stop)
                .named("Approach Tag " + tagId + " To " + targetDistance.in(Feet) + " ft");
    }

    // TAG-RELATIVE LINEUPS

    /** Converts a {@link TagOffset} into a field-space goal pose for {@code tagPose}. */
    public static Pose2d computeTagRelativePose(Pose2d tagPose, TagOffset offset) {
        return tagPose.transformBy(
                new Transform2d(
                        offset.standoffFromTag(),
                        offset.lateralOffset(),
                        Rotation2d.PI.plus(offset.headingOffset())));
    }

    /**
     * Drives smoothly to a tag-relative pose (like a reef branch or coral station) and ends once
     * settled within tolerance.
     */
    public static Command alignToTagPose(Drive drive, int tagId, TagOffset offset) {
        return drive.run(
                        coroutine -> {
                            var tagPoseOpt = Constants.FIELD.getTagPose(tagId);
                            if (tagPoseOpt.isEmpty()) {
                                return;
                            }
                            var goalPose =
                                    computeTagRelativePose(tagPoseOpt.get().toPose2d(), offset);
                            driveToPoseLoop(drive, goalPose, coroutine);
                        })
                .whenExited(drive::stop)
                .named("Align To Tag " + tagId);
    }

    /**
     * Picks the nearest tag from {@code candidateTagIds} (or any field tag if none are given) when
     * started, then drives to {@code offset} relative to that tag and ends once settled.
     */
    public static Command alignToNearestTag(
            Drive drive, Vision vision, TagOffset offset, int... candidateTagIds) {
        return drive.run(
                        coroutine -> {
                            var nearestId =
                                    vision.getNearestFieldTagId(drive.getPose(), candidateTagIds);
                            if (nearestId.isEmpty()) {
                                return;
                            }
                            var tagPoseOpt = vision.getTagPose(nearestId.get());
                            if (tagPoseOpt.isEmpty()) {
                                return;
                            }
                            Logger.recordOutput("VisionCommands/AlignTagId", nearestId.get());
                            var goalPose =
                                    computeTagRelativePose(tagPoseOpt.get().toPose2d(), offset);
                            driveToPoseLoop(drive, goalPose, coroutine);
                        })
                .whenExited(drive::stop)
                .named("Align To Nearest Tag");
    }

    // Profiling straight-line distance to the goal instead of X and Y separately keeps the path
    // straight and carries our entry velocity cleanly into the lineup.
    private static void driveToPoseLoop(Drive drive, Pose2d goalPose, Coroutine coroutine) {
        var c =
                new SwerveRequest.ApplyFieldVelocity()
                        .withForwardPerspective(ForwardPerspectiveValue.BlueAlliance)
                        .withDriveRequestType(DriveRequestType.Velocity);

        var distancePid =
                new ProfiledPIDController(
                        ALIGN_TRANSLATION_P,
                        0.0,
                        ALIGN_TRANSLATION_D,
                        new TrapezoidProfile.Constraints(
                                ALIGN_MAX_VELOCITY.in(MetersPerSecond),
                                ALIGN_MAX_ACCELERATION.in(MetersPerSecondPerSecond)));

        var headingPid =
                new ProfiledPIDController(
                        ALIGN_HEADING_P,
                        0.0,
                        ALIGN_HEADING_D,
                        new TrapezoidProfile.Constraints(
                                ALIGN_MAX_ANGULAR_VELOCITY.in(RadiansPerSecond),
                                ALIGN_MAX_ANGULAR_ACCELERATION.in(RadiansPerSecondPerSecond)));
        headingPid.enableContinuousInput(-Math.PI, Math.PI);

        var startPose = drive.getPose();
        var startVel = drive.getFieldVelocity();
        var startToGoal = goalPose.getTranslation().minus(startPose.getTranslation());
        var startDist = startToGoal.getNorm();
        // Negative when already moving toward the goal since remaining distance is shrinking.
        double initialApproachSpeed =
                startDist > 1e-4
                        ? -(startVel.vx * startToGoal.getX() + startVel.vy * startToGoal.getY())
                                / startDist
                        : 0.0;
        distancePid.reset(startDist, initialApproachSpeed);
        headingPid.reset(startPose.getRotation().getRadians(), startVel.omega);

        // We can pass through the target at speed. Give the robot time to settle.
        var settledDebouncer = new Debouncer(ALIGN_SETTLE_TIME.in(Seconds), DebounceType.RISING);
        var posTol = ALIGN_TRANSLATION_TOLERANCE.in(Meters);
        var rotTol = ALIGN_HEADING_TOLERANCE.in(Radians);

        Logger.recordOutput("VisionCommands/AlignGoalPose", goalPose);
        var position = startPose.getTranslation();
        while (true) {
            var pose = drive.getPose();
            // Average the position before measuring the error. If we average distances,
            // an inch left and an inch right still look like we're an inch away.
            position = position.interpolate(pose.getTranslation(), POSITION_WEIGHT);
            var toGoal = goalPose.getTranslation().minus(position);
            var distError = toGoal.getNorm();
            double headingErrorRad =
                    Math.abs(
                            MathUtil.angleModulus(
                                    goalPose.getRotation().getRadians()
                                            - pose.getRotation().getRadians()));

            var withinTol = distError <= posTol && headingErrorRad <= rotTol;
            var settled = settledDebouncer.calculate(withinTol);

            Logger.recordOutputMeasure(
                    "VisionCommands/AlignTranslationError",
                    Inches.of(Meters.of(distError).in(Inches)));
            Logger.recordOutput(
                    "VisionCommands/AlignHeadingErrorDeg", Math.toDegrees(headingErrorRad));
            Logger.recordOutput("VisionCommands/Aligned", settled);

            if (settled) {
                return;
            }

            // The remaining distance decreases as we drive forward, so we flip the sign.
            double speed =
                    distError > 1e-4
                            ? Math.clamp(
                                    -distancePid.calculate(distError, 0.0),
                                    0.0,
                                    ALIGN_MAX_VELOCITY.in(MetersPerSecond))
                            : 0.0;
            var vx = distError > 1e-4 ? speed * (toGoal.getX() / distError) : 0.0;
            var vy = distError > 1e-4 ? speed * (toGoal.getY() / distError) : 0.0;
            double omega =
                    headingPid.calculate(
                            pose.getRotation().getRadians(), goalPose.getRotation().getRadians());

            drive.setControl(c.withVelocity(new ChassisVelocities(vx, vy, omega)));
            coroutine.yield();
        }
    }
}
