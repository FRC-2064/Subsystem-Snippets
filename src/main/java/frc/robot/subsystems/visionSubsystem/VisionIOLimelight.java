package frc.robot.subsystems.visionSubsystem;

import static frc.robot.subsystems.visionSubsystem.VisionConstants.Filtering.*;
import static frc.robot.subsystems.visionSubsystem.VisionConstants.Limelight.*;
import static org.wpilib.units.Units.*;

import com.limelightvision.FiducialTarget;
import com.limelightvision.IMUMode;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import com.limelightvision.PoseEstimateType;
import frc.robot.subsystems.visionSubsystem.VisionConstants.CameraConfig;
import java.util.ArrayList;
import java.util.HashSet;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.AngularVelocity;

/**
 * Limelight 4 driver using LimelightLib 2. We push the camera mount from code, throttle frames and
 * seed the internal IMU while disabled, then switch to 1 kHz IMU assist at full framerate when
 * enabled. Draining {@link Limelight#readResultsQueue()} every loop makes sure high-FPS frames are
 * neither dropped nor counted twice.
 */
public class VisionIOLimelight implements VisionIO {
    private final Limelight limelight;
    private Boolean lastDisabled = null;
    private boolean disabled = true;
    private double lastTargetTimestamp = Double.NEGATIVE_INFINITY;
    private TargetObservation heldTarget = TargetObservation.EMPTY;
    private TagObservation[] heldTags = new TagObservation[0];

    public VisionIOLimelight(CameraConfig config) {
        var cameraPoseRobotSpace = new Pose3d().plus(config.robotToCamera());
        limelight = new Limelight(config.name(), cameraPoseRobotSpace).withTelemetry(false);
        limelight.setIMUAssistAlpha(IMU_ASSIST_ALPHA);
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
            limelight.setThrottle(DISABLED_THROTTLE);
        } else {
            limelight.setIMUMode(IMUMode.INTERNAL_EXTERNAL_ASSIST);
            limelight.setThrottle(ENABLED_THROTTLE);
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

        var tagIds = new HashSet<Integer>();
        var poseObservations = new ArrayList<PoseObservation>();

        var results = limelight.readResultsQueue();
        LimelightResults latestValid = null;

        for (var result : results) {
            if (result == null
                    || !result.valid
                    || (result.error != null && !result.error.isEmpty())
                    || result.receiveTimestampSeconds <= 0.0) {
                continue;
            }
            latestValid = result;

            double latencySeconds =
                    (result.captureLatencyMillis + result.targetingLatencyMillis) / 1000.0;
            var timestamp = result.receiveTimestampSeconds - latencySeconds;

            var fieldedCount = 0;
            var totalDist = 0.0;
            var singleTagAmbiguity = 0.0;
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

            // While disabled with 2+ tags, prefer MT1 so vision can check heading before the match.
            // While enabled, use MT2 so the gyro prevents single-tag reflection flips.
            var preferMt1 = disabled && fieldedCount >= 2;
            var poseType = preferMt1 ? PoseEstimateType.MT1_WPIBLUE : PoseEstimateType.MT2_WPIBLUE;
            var robotPose = result.getRobotPose(poseType);

            if (isValidPose(robotPose)) {
                var obsType =
                        preferMt1 ? PoseObservationType.MEGATAG_1 : PoseObservationType.MEGATAG_2;
                double ambiguity =
                        (obsType == PoseObservationType.MEGATAG_1 && fieldedCount == 1)
                                ? singleTagAmbiguity
                                : 0.0;
                poseObservations.add(
                        new PoseObservation(
                                timestamp,
                                robotPose,
                                ambiguity,
                                fieldedCount,
                                avgDistance,
                                obsType));
            } else if (!preferMt1) {
                // Fall back to MT1 right after boot before MT2 has received orientation.
                var mt1Pose = result.getRobotPose(PoseEstimateType.MT1_WPIBLUE);
                if (isValidPose(mt1Pose)) {
                    var ambiguity = fieldedCount == 1 ? singleTagAmbiguity : 0.0;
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

        var now = Timer.getTimestamp();
        if (latestValid != null) {
            updateHeldTargets(latestValid, now);
        } else if (!inputs.connected
                || (now - lastTargetTimestamp) > TARGET_HOLD_TIME.in(Seconds)) {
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
            var tags = new TagObservation[latest.fiducialTargets.length];
            for (int i = 0; i < latest.fiducialTargets.length; i++) {
                var f = latest.fiducialTargets[i];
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
