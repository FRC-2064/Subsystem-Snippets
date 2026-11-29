package frc.robot.subsystems.vision;

import static frc.robot.subsystems.vision.VisionConstants.*;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Seconds;

import com.limelightvision.FiducialTarget;
import com.limelightvision.IMUMode;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import com.limelightvision.PoseEstimateType;
import frc.robot.subsystems.vision.VisionConstants.CameraConfig;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.AngularVelocity;

/**
 * Limelight 4 implementation of {@link VisionIO} built on LimelightLib 2.
 *
 * <p>Key LL4 behaviors handled here:
 *
 * <ul>
 *   <li>Pushes {@code robotToCamera} directly in WPILib NWU coordinates so code is the single
 *       source of truth.
 *   <li>While disabled: sets {@link IMUMode#EXTERNAL_SEED_INTERNAL} to calibrate the LL4's internal
 *       IMU against the drivetrain gyro and throttles capture rate to prevent overheating.
 *   <li>While enabled: switches to {@link IMUMode#INTERNAL_EXTERNAL_ASSIST} at full framerate for 1
 *       kHz internal IMU tracking with gentle Pigeon 2 drift correction.
 *   <li>Drains the atomic MessagePack queue ({@link Limelight#readResultsQueue()}) every loop so
 *       high-FPS frames are never dropped and stale frames are never double-counted.
 * </ul>
 */
public class VisionIOLimelight implements VisionIO {
  private final Limelight limelight;
  private Boolean lastDisabled = null;
  private boolean disabled = true;
  private double lastTargetTimestamp = Double.NEGATIVE_INFINITY;
  private TargetObservation heldTarget = TargetObservation.EMPTY;
  private TagObservation[] heldTags = new TagObservation[0];

  public VisionIOLimelight(CameraConfig config) {
    Pose3d cameraPoseRobotSpace = new Pose3d().plus(config.robotToCamera());
    this.limelight = new Limelight(config.name(), cameraPoseRobotSpace).withTelemetry(false);
    this.limelight.setIMUAssistAlpha(LL4_IMU_ASSIST_ALPHA);
  }

  @Override
  public void setRobotOrientation(Rotation2d heading, AngularVelocity yawRate) {
    limelight.setRobotOrientation(
        heading.getDegrees(), yawRate.in(DegreesPerSecond), 0.0, 0.0, 0.0, 0.0, false);
  }

  @Override
  public void setDisabledMode(boolean disabled) {
    this.disabled = disabled;
    if (lastDisabled != null && lastDisabled == disabled) {
      return;
    }
    lastDisabled = disabled;
    if (disabled) {
      limelight.setIMUMode(IMUMode.EXTERNAL_SEED_INTERNAL);
      limelight.setThrottle(LL4_DISABLED_THROTTLE);
    } else {
      limelight.setIMUMode(IMUMode.INTERNAL_EXTERNAL_ASSIST);
      limelight.setThrottle(LL4_ENABLED_THROTTLE);
    }
  }

  @Override
  public void setPipelineIndex(int index) {
    limelight.setPipelineIndex(index);
  }

  @Override
  public void setPriorityTagId(int tagId) {
    limelight.setPriorityTagIDOverride(tagId);
  }

  @Override
  public void clearPriorityTagId() {
    limelight.clearPriorityTagIDOverride();
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    inputs.connected = limelight.isConnected();

    Set<Integer> tagIds = new HashSet<>();
    List<PoseObservation> poseObservations = new ArrayList<>();

    LimelightResults[] results = limelight.readResultsQueue();
    LimelightResults latestValid = null;

    for (LimelightResults result : results) {
      if (result == null
          || !result.valid
          || (result.error != null && !result.error.isEmpty())
          || result.receiveTimestampSeconds <= 0.0) {
        continue;
      }
      latestValid = result;

      double latencySeconds =
          (result.captureLatencyMillis + result.targetingLatencyMillis) / 1000.0;
      double timestamp = result.receiveTimestampSeconds - latencySeconds;

      int fieldedCount = 0;
      double totalDist = 0.0;
      double singleTagAmbiguity = 0.0;
      if (result.fiducialTargets != null) {
        for (FiducialTarget fiducial : result.fiducialTargets) {
          tagIds.add(fiducial.fiducialId);
          if (fiducial.fielded) {
            fieldedCount++;
            totalDist += fiducial.getDistanceToCamera();
            singleTagAmbiguity = fiducial.ambiguity;
          }
        }
      }

      if (fieldedCount == 0) {
        continue;
      }
      double avgDistance =
          result.avgTagDistanceMeters > 0.0
              ? result.avgTagDistanceMeters
              : totalDist / fieldedCount;

      // While disabled with >=2 tags, prefer MegaTag1 so multi-tag vision can verify/seed heading
      // pre-match without relying on the gyro. Otherwise use MegaTag2 (gyro-constrained, no flips).
      boolean preferMt1 = disabled && fieldedCount >= 2;
      PoseEstimateType poseType =
          preferMt1 ? PoseEstimateType.MT1_WPIBLUE : PoseEstimateType.MT2_WPIBLUE;
      Pose3d robotPose = result.getRobotPose(poseType);

      if (isValidPose(robotPose)) {
        PoseObservationType obsType =
            preferMt1 ? PoseObservationType.MEGATAG_1 : PoseObservationType.MEGATAG_2;
        double ambiguity =
            (obsType == PoseObservationType.MEGATAG_1 && fieldedCount == 1)
                ? singleTagAmbiguity
                : 0.0;
        poseObservations.add(
            new PoseObservation(
                timestamp, robotPose, ambiguity, fieldedCount, avgDistance, obsType));
      } else if (!preferMt1) {
        // Fallback to MT1 if MT2 hasn't received orientation yet (e.g., immediately after boot).
        Pose3d mt1Pose = result.getRobotPose(PoseEstimateType.MT1_WPIBLUE);
        if (isValidPose(mt1Pose)) {
          double ambiguity = fieldedCount == 1 ? singleTagAmbiguity : 0.0;
          poseObservations.add(
              new PoseObservation(
                  timestamp,
                  mt1Pose,
                  ambiguity,
                  fieldedCount,
                  avgDistance,
                  PoseObservationType.MEGATAG_1));
        }
      }
    }

    double now = Timer.getTimestamp();
    if (latestValid != null) {
      updateHeldTargets(latestValid, now);
    } else if (!inputs.connected || (now - lastTargetTimestamp) > TARGET_HOLD_TIME.in(Seconds)) {
      heldTarget = TargetObservation.EMPTY;
      heldTags = new TagObservation[0];
    }

    inputs.latestTarget = heldTarget;
    inputs.tagObservations = heldTags;
    inputs.poseObservations = poseObservations.toArray(PoseObservation[]::new);
    inputs.tagIds = tagIds.stream().mapToInt(Integer::intValue).toArray();
  }

  private void updateHeldTargets(LimelightResults latest, double now) {
    if (latest.fiducialTargets != null && latest.fiducialTargets.length > 0) {
      TagObservation[] tags = new TagObservation[latest.fiducialTargets.length];
      for (int i = 0; i < latest.fiducialTargets.length; i++) {
        FiducialTarget f = latest.fiducialTargets[i];
        tags[i] =
            new TagObservation(
                f.fiducialId,
                Rotation2d.fromDegrees(f.txDegrees),
                Rotation2d.fromDegrees(f.tyDegrees),
                f.getDistanceToCamera(),
                f.targetAreaPercent,
                f.ambiguity);
      }
      heldTags = tags;
      heldTarget =
          new TargetObservation(
              true,
              latest.fiducialTargets[0].fiducialId,
              Rotation2d.fromDegrees(latest.txDegrees),
              Rotation2d.fromDegrees(latest.tyDegrees));
      lastTargetTimestamp = now;
    } else if (latest.getTargetCount() > 0) {
      heldTags = new TagObservation[0];
      heldTarget =
          new TargetObservation(
              true,
              -1,
              Rotation2d.fromDegrees(latest.txDegrees),
              Rotation2d.fromDegrees(latest.tyDegrees));
      lastTargetTimestamp = now;
    } else {
      heldTags = new TagObservation[0];
      heldTarget = TargetObservation.EMPTY;
      lastTargetTimestamp = Double.NEGATIVE_INFINITY;
    }
  }

  private static boolean isValidPose(Pose3d pose) {
    return pose != null && (pose.getX() != 0.0 || pose.getY() != 0.0);
  }

  @Override
  public void close() {
    limelight.close();
  }
}
