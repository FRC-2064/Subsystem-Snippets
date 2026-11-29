package frc.robot.subsystems.vision;

import static frc.robot.subsystems.drive.DriveConstants.DEADBAND;
import static frc.robot.subsystems.drive.DriveConstants.MAX_ANGULAR_RATE;
import static frc.robot.subsystems.drive.DriveConstants.MAX_SPEED;
import static frc.robot.subsystems.vision.VisionConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.ctre.phoenix6.swerve.SwerveRequest.TargetDirectionPerspectiveValue;
import frc.robot.Constants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.Vision.LiveTagObservation;
import frc.robot.subsystems.vision.VisionConstants.TagOffset;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.DoubleUnaryOperator;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Distance;

/**
 * Reusable Commands v3 examples for every common FRC vision workflow:
 *
 * <ul>
 *   <li><b>Odometry seeding:</b> {@link #seedOdometryFromVision} (continuous Kalman fusion runs
 *       automatically inside {@link Vision}).
 *   <li><b>Aiming at a specific AprilTag (field-pose backed):</b> {@link #aimAtTag} keeps driver
 *       translation while locking chassis heading onto a tag's field pose—immune to temporary
 *       occlusions.
 *   <li><b>Aiming at a specific AprilTag (direct visual servo):</b> {@link #visualServoAimAtTag}
 *       servos directly off live camera {@code tx} with zero dependence on field localization.
 *   <li><b>Shooting games (fixed-shooter chassis aim):</b> {@link #aimAtTarget} and {@link
 *       #aimAtTargetOnTheMove} lock drivetrain heading onto an alliance-flipped field target (with
 *       optional shoot-on-the-move velocity lead).
 *   <li><b>Getting within a specific distance of a tag:</b> {@link #approachTagToDistance} drives
 *       to a standoff radius around a tag while facing it.
 *   <li><b>Pick-and-place lineups (2025 Reefscape style):</b> {@link #alignToTagPose} and {@link
 *       #alignToNearestTag} drive smoothly to a tag-relative {@link TagOffset} (left/right reef
 *       branch, center algae, coral station, etc.).
 * </ul>
 */
public final class VisionCommands {
  private VisionCommands() {}

  // =========================================================================
  // 1. Odometry Seeding (continuous fusion happens automatically in Vision)
  // =========================================================================

  /**
   * One-shot command that snaps drivetrain odometry to the latest accepted vision pose (if seen
   * within the last 0.5 s). Handy pre-match or as a driver recovery button if wheels slipped badly.
   */
  public static Command seedOdometryFromVision(Drive drive, Vision vision) {
    return drive
        .run(
            coroutine ->
                vision
                    .getLatestAcceptedPose(0.5)
                    .ifPresent(
                        pose -> {
                          drive.resetPose(pose);
                          Logger.recordOutput("VisionCommands/SeededPose", pose);
                        }))
        .named("Seed Odometry From Vision");
  }

  // =========================================================================
  // 2. Aiming at a Specific Tag (Field-Pose Backed)
  // =========================================================================

  /**
   * Locks chassis heading onto a specific AprilTag's field position while the driver retains full
   * field-centric translation control (front of robot faces the tag).
   */
  public static Command aimAtTag(
      Drive drive, int tagId, DoubleSupplier forward, DoubleSupplier left) {
    return aimAtTag(drive, tagId, Rotation2d.ZERO, forward, left);
  }

  /**
   * Locks chassis heading onto a specific AprilTag's field position with a robot heading offset
   * (e.g. {@code Rotation2d.PI} for a rear-facing shooter or intake).
   */
  public static Command aimAtTag(
      Drive drive,
      int tagId,
      Rotation2d headingOffset,
      DoubleSupplier forward,
      DoubleSupplier left) {
    Optional<Pose3d> tagPose = Constants.FIELD.getTagPose(tagId);
    if (tagPose.isEmpty()) {
      return drive.idleCommand();
    }
    Translation2d tagXy = tagPose.get().toPose2d().getTranslation();
    return aimAtTargetOnTheMove(
        drive, () -> tagXy, distMeters -> 0.0, headingOffset, forward, left, "Aim At Tag " + tagId);
  }

  // =========================================================================
  // 3. Aiming at a Specific Tag (Direct Live-Camera Visual Servo)
  // =========================================================================

  /**
   * Servos chassis rotation directly off live camera {@code tx} for a specific AprilTag while the
   * driver retains field-centric translation control.
   *
   * <p>Unlike {@link #aimAtTag}, this does not rely on global field localization. It accounts for
   * whichever camera sees the tag (including cameras mounted at a yaw angle like rear/corner Lumas)
   * so the robot faces the tag directly with {@code headingOffset} (front = {@code ZERO}).
   */
  public static Command visualServoAimAtTag(
      Drive drive,
      Vision vision,
      int tagId,
      Rotation2d headingOffset,
      DoubleSupplier forward,
      DoubleSupplier left) {
    return drive
        .run(
            coroutine -> {
              SwerveRequest.FieldCentric request =
                  new SwerveRequest.FieldCentric()
                      .withDeadband(MAX_SPEED.in(MetersPerSecond) * DEADBAND)
                      .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

              PIDController yawPid = new PIDController(VISUAL_SERVO_KP, 0.0, VISUAL_SERVO_KD);
              yawPid.enableContinuousInput(-Math.PI, Math.PI);
              yawPid.setTolerance(AIM_TOLERANCE.in(Radians));

              vision.setPriorityTagId(tagId);
              try {
                while (true) {
                  double vx = forward.getAsDouble() * MAX_SPEED.in(MetersPerSecond);
                  double vy = left.getAsDouble() * MAX_SPEED.in(MetersPerSecond);
                  double omega = 0.0;

                  Optional<LiveTagObservation> live = vision.getLiveTag(tagId);
                  boolean hasTag = live.isPresent();
                  if (hasTag) {
                    LiveTagObservation seen = live.get();
                    // Camera optical +tx is to the right -> CCW bearing to tag in camera frame is
                    // -tx. Add the camera's mounted yaw in robot space to get robot-frame bearing.
                    double cameraYawRad = seen.robotToCamera().getRotation().getZ();
                    double tagBearingRobotRad = cameraYawRad - seen.observation().tx().getRadians();
                    double headingErrorRad =
                        MathUtil.angleModulus(tagBearingRobotRad - headingOffset.getRadians());

                    omega =
                        Math.clamp(
                            yawPid.calculate(-headingErrorRad, 0.0),
                            -MAX_ANGULAR_RATE.in(RadiansPerSecond),
                            MAX_ANGULAR_RATE.in(RadiansPerSecond));
                    Logger.recordOutput(
                        "VisionCommands/VisualServoErrorDeg", Math.toDegrees(headingErrorRad));
                    Logger.recordOutput("VisionCommands/VisualServoCamera", seen.cameraName());
                  }
                  Logger.recordOutput("VisionCommands/VisualServoHasTag", hasTag);
                  Logger.recordOutput(
                      "VisionCommands/VisualServoAimed", hasTag && yawPid.atSetpoint());

                  drive.setControl(
                      request.withVelocityX(vx).withVelocityY(vy).withRotationalRate(omega));
                  coroutine.yield();
                }
              } finally {
                vision.clearPriorityTagId();
              }
            })
        .named("Visual Servo Tag " + tagId);
  }

  // =========================================================================
  // 4. Aiming for Shooting Games (Fixed-Shooter Static & Shoot-on-the-Move)
  // =========================================================================

  /**
   * Shooting-game chassis aim: driver controls field-centric translation while the drivetrain locks
   * heading onto a field target (e.g. alliance-flipped speaker or hub) with angular-rate
   * feedforward for smooth tracking while strafing.
   */
  public static Command aimAtTarget(
      Drive drive,
      Supplier<Translation2d> targetSupplier,
      Rotation2d headingOffset,
      DoubleSupplier forward,
      DoubleSupplier left) {
    return aimAtTargetOnTheMove(
        drive, targetSupplier, distMeters -> 0.0, headingOffset, forward, left, "Aim At Target");
  }

  /**
   * Shoot-on-the-move chassis aim for a fixed (non-turret) shooter. Leads the chassis heading by
   * iterating {@code virtualTarget = target - fieldVelocity * timeOfFlight(distance)} and feeds
   * forward the target's bearing rate so the drivetrain stays locked while translating.
   *
   * @param targetSupplier alliance-flipped field position to aim at
   * @param timeOfFlightSeconds maps distance (meters) to projectile time of flight (seconds)
   * @param headingOffset robot heading offset relative to facing the target ({@code ZERO} = front
   *     shooter, {@code PI} = rear shooter)
   * @param forward driver forward joystick fraction (-1..1)
   * @param left driver left joystick fraction (-1..1)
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
    return drive
        .run(
            coroutine -> {
              SwerveRequest.FieldCentricFacingAngle request =
                  new SwerveRequest.FieldCentricFacingAngle()
                      .withDeadband(MAX_SPEED.in(MetersPerSecond) * DEADBAND)
                      .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective)
                      .withTargetDirectionPerspective(TargetDirectionPerspectiveValue.BlueAlliance)
                      .withHeadingPID(AIM_HEADING_KP, AIM_HEADING_KI, AIM_HEADING_KD)
                      .withMaxAbsRotationalRate(MAX_ANGULAR_RATE)
                      .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
              request.HeadingController.enableContinuousInput(-Math.PI, Math.PI);

              while (true) {
                Pose2d pose = drive.getPose();
                ChassisVelocities fieldVel = drive.getFieldVelocity();
                Translation2d realTarget = targetSupplier.get();

                // Iterative shoot-on-the-move lead (same idea as AimSolver, applied to chassis
                // yaw).
                Translation2d virtualTarget = realTarget;
                for (int i = 0; i < 3; i++) {
                  double dist = pose.getTranslation().getDistance(virtualTarget);
                  double tof = Math.max(0.0, timeOfFlightSeconds.applyAsDouble(dist));
                  virtualTarget =
                      realTarget.minus(new Translation2d(fieldVel.vx * tof, fieldVel.vy * tof));
                }

                Translation2d toTarget = virtualTarget.minus(pose.getTranslation());
                double distSq =
                    toTarget.getX() * toTarget.getX() + toTarget.getY() * toTarget.getY();

                Rotation2d desiredHeading =
                    toTarget
                        .getAngle()
                        .map(angle -> angle.plus(headingOffset))
                        .orElse(pose.getRotation());

                // Bearing rate feedforward: d(atan2(dy, dx))/dt when robot translates at (vx, vy).
                double bearingRateRadPerSec =
                    distSq > 1e-2
                        ? (toTarget.getX() * (-fieldVel.vy) - toTarget.getY() * (-fieldVel.vx))
                            / distSq
                        : 0.0;

                double headingErrorDeg =
                    Math.abs(desiredHeading.minus(pose.getRotation()).getDegrees());

                Logger.recordOutput(
                    "VisionCommands/AimVirtualTarget", new Pose2d(virtualTarget, desiredHeading));
                Logger.recordOutput("VisionCommands/AimErrorDeg", headingErrorDeg);
                Logger.recordOutput(
                    "VisionCommands/Aimed", headingErrorDeg <= AIM_TOLERANCE.in(Degrees));

                drive.setControl(
                    request
                        .withVelocityX(forward.getAsDouble() * MAX_SPEED.in(MetersPerSecond))
                        .withVelocityY(left.getAsDouble() * MAX_SPEED.in(MetersPerSecond))
                        .withTargetDirection(desiredHeading)
                        .withTargetRateFeedforward(bearingRateRadPerSec));
                coroutine.yield();
              }
            })
        .named(name);
  }

  // =========================================================================
  // 5. Getting Within a Specific Distance of a Tag
  // =========================================================================

  /**
   * Drives the robot to a target standoff distance from a specific AprilTag while facing it (front
   * of robot faces the tag), finishing automatically once settled within tolerance.
   *
   * <p>The goal point sits on the circle of radius {@code targetDistance} around the tag along the
   * robot's approach line (clamped to the front hemisphere of the tag so it never drives behind a
   * wall or reef structure).
   */
  public static Command approachTagToDistance(
      Drive drive, int tagId, Distance targetDistance, Rotation2d headingOffset) {
    return drive
        .run(
            coroutine -> {
              Optional<Pose3d> tagPoseOpt = Constants.FIELD.getTagPose(tagId);
              if (tagPoseOpt.isEmpty()) {
                return;
              }
              Pose2d tagPose = tagPoseOpt.get().toPose2d();
              Pose2d startPose = drive.getPose();

              // Approach direction from tag toward robot, clamped to +/- 75 deg of tag face normal
              // so the goal always stays on the accessible front side of the AprilTag.
              Translation2d fromTag = startPose.getTranslation().minus(tagPose.getTranslation());
              Rotation2d approachAngle = fromTag.getAngle().orElse(tagPose.getRotation());
              double relativeRad =
                  Math.clamp(
                      MathUtil.angleModulus(
                          approachAngle.minus(tagPose.getRotation()).getRadians()),
                      Math.toRadians(-75.0),
                      Math.toRadians(75.0));
              Rotation2d clampedDir =
                  tagPose.getRotation().plus(Rotation2d.fromRadians(relativeRad));

              Translation2d goalXy =
                  tagPose
                      .getTranslation()
                      .plus(new Translation2d(targetDistance.in(Meters), clampedDir));
              Rotation2d goalHeading = clampedDir.plus(Rotation2d.PI).plus(headingOffset);
              Pose2d goalPose = new Pose2d(goalXy, goalHeading);

              driveToPoseLoop(drive, goalPose, coroutine);
            })
        .named("Approach Tag " + tagId + " To " + targetDistance.in(Meters) + "m");
  }

  // =========================================================================
  // 6. Pick-and-Place Tag-Relative Lineups (2025 Reefscape Style)
  // =========================================================================

  /**
   * Computes the field-space goal {@link Pose2d} corresponding to a {@link TagOffset} relative to
   * an AprilTag's pose (+X out of the tag face, +Y to tag left).
   */
  public static Pose2d computeTagRelativePose(Pose2d tagPose, TagOffset offset) {
    return tagPose.transformBy(
        new Transform2d(
            offset.standoffFromTag(),
            offset.lateralOffset(),
            Rotation2d.PI.plus(offset.headingOffset())));
  }

  /**
   * Drives smoothly to an exact tag-relative pose (e.g. {@link VisionConstants#REEF_LEFT_BRANCH},
   * {@link VisionConstants#REEF_RIGHT_BRANCH}, {@link VisionConstants#CORAL_STATION}), ending once
   * settled within translation and heading tolerances.
   */
  public static Command alignToTagPose(Drive drive, int tagId, TagOffset offset) {
    return drive
        .run(
            coroutine -> {
              Optional<Pose3d> tagPoseOpt = Constants.FIELD.getTagPose(tagId);
              if (tagPoseOpt.isEmpty()) {
                return;
              }
              Pose2d goalPose = computeTagRelativePose(tagPoseOpt.get().toPose2d(), offset);
              driveToPoseLoop(drive, goalPose, coroutine);
            })
        .named("Align To Tag " + tagId);
  }

  /**
   * Pick-and-place driver button command (2025 Reefscape style): picks the nearest AprilTag among
   * {@code candidateTagIds} (or all tags on {@link Constants#FIELD} if none are passed) when the
   * button is pressed, then drives smoothly to {@code offset} relative to that tag.
   */
  public static Command alignToNearestTag(
      Drive drive, Vision vision, TagOffset offset, int... candidateTagIds) {
    return drive
        .run(
            coroutine -> {
              Optional<Integer> nearestId =
                  vision.getNearestFieldTagId(drive.getPose(), candidateTagIds);
              if (nearestId.isEmpty()) {
                return;
              }
              Optional<Pose3d> tagPoseOpt = vision.getTagPose(nearestId.get());
              if (tagPoseOpt.isEmpty()) {
                return;
              }
              Logger.recordOutput("VisionCommands/AlignTagId", nearestId.get());
              Pose2d goalPose = computeTagRelativePose(tagPoseOpt.get().toPose2d(), offset);
              driveToPoseLoop(drive, goalPose, coroutine);
            })
        .named("Align To Nearest Tag");
  }

  /**
   * Shared profiled straight-line pose controller used by {@link #alignToTagPose}, {@link
   * #alignToNearestTag}, and {@link #approachTagToDistance}.
   *
   * <p>Controlling scalar distance along the vector to the goal (instead of independent X and Y
   * profiles) guarantees a straight approach path and preserves existing robot velocity on entry.
   */
  private static void driveToPoseLoop(
      Drive drive, Pose2d goalPose, org.wpilib.command3.Coroutine coroutine) {
    SwerveRequest.ApplyFieldVelocity fieldVelocityRequest =
        new SwerveRequest.ApplyFieldVelocity()
            .withForwardPerspective(ForwardPerspectiveValue.BlueAlliance)
            .withDriveRequestType(DriveRequestType.Velocity);

    ProfiledPIDController distancePid =
        new ProfiledPIDController(
            ALIGN_TRANSLATION_KP,
            0.0,
            ALIGN_TRANSLATION_KD,
            new TrapezoidProfile.Constraints(
                ALIGN_MAX_VELOCITY.in(MetersPerSecond),
                ALIGN_MAX_ACCELERATION.in(MetersPerSecondPerSecond)));

    ProfiledPIDController headingPid =
        new ProfiledPIDController(
            ALIGN_HEADING_KP,
            0.0,
            ALIGN_HEADING_KD,
            new TrapezoidProfile.Constraints(
                ALIGN_MAX_ANGULAR_VELOCITY.in(RadiansPerSecond),
                ALIGN_MAX_ANGULAR_ACCELERATION.in(RadiansPerSecondPerSecond)));
    headingPid.enableContinuousInput(-Math.PI, Math.PI);

    Pose2d startPose = drive.getPose();
    ChassisVelocities startVel = drive.getFieldVelocity();
    Translation2d startToGoal = goalPose.getTranslation().minus(startPose.getTranslation());
    double startDist = startToGoal.getNorm();
    // Rate of change of remaining distance (negative when already moving toward the goal).
    double initialApproachSpeed =
        startDist > 1e-4
            ? -(startVel.vx * startToGoal.getX() + startVel.vy * startToGoal.getY()) / startDist
            : 0.0;
    distancePid.reset(startDist, initialApproachSpeed);
    headingPid.reset(startPose.getRotation().getRadians(), startVel.omega);

    Debouncer settledDebouncer = new Debouncer(ALIGN_SETTLE_TIME.in(Seconds), DebounceType.RISING);
    double posTol = ALIGN_TRANSLATION_TOLERANCE.in(Meters);
    double rotTol = ALIGN_HEADING_TOLERANCE.in(Radians);

    Logger.recordOutput("VisionCommands/AlignGoalPose", goalPose);
    try {
      while (true) {
        Pose2d pose = drive.getPose();
        Translation2d toGoal = goalPose.getTranslation().minus(pose.getTranslation());
        double distError = toGoal.getNorm();
        double headingErrorRad =
            Math.abs(
                MathUtil.angleModulus(
                    goalPose.getRotation().getRadians() - pose.getRotation().getRadians()));

        boolean withinTol = distError <= posTol && headingErrorRad <= rotTol;
        boolean settled = settledDebouncer.calculate(withinTol);

        Logger.recordOutput("VisionCommands/AlignTranslationErrorMeters", distError);
        Logger.recordOutput("VisionCommands/AlignHeadingErrorDeg", Math.toDegrees(headingErrorRad));
        Logger.recordOutput("VisionCommands/Aligned", settled);

        if (settled) {
          drive.setControl(fieldVelocityRequest.withVelocity(new ChassisVelocities()));
          return;
        }

        // Distance PID drives remaining distance toward 0 -> negate output to get speed toward
        // goal.
        double speed =
            distError > 1e-4
                ? Math.clamp(
                    -distancePid.calculate(distError, 0.0),
                    0.0,
                    ALIGN_MAX_VELOCITY.in(MetersPerSecond))
                : 0.0;
        double vx = distError > 1e-4 ? speed * (toGoal.getX() / distError) : 0.0;
        double vy = distError > 1e-4 ? speed * (toGoal.getY() / distError) : 0.0;
        double omega =
            headingPid.calculate(
                pose.getRotation().getRadians(), goalPose.getRotation().getRadians());

        drive.setControl(fieldVelocityRequest.withVelocity(new ChassisVelocities(vx, vy, omega)));
        coroutine.yield();
      }
    } finally {
      Logger.recordOutput("VisionCommands/Aligned", false);
    }
  }
}
