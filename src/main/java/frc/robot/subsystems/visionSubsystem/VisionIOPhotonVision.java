package frc.robot.subsystems.visionSubsystem;

import static frc.robot.subsystems.visionSubsystem.VisionConstants.Filtering.*;
import static org.wpilib.units.Units.*;

import frc.robot.Constants;
import frc.robot.subsystems.visionSubsystem.VisionConstants.CameraConfig;
import java.util.ArrayList;
import java.util.HashSet;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.AngularVelocity;

/**
 * Seeing two tags helps us tell which way we're facing. If we only see one while driving, we use
 * the gyro to help work out our position.
 */
public class VisionIOPhotonVision implements VisionIO {
    protected final PhotonCamera camera;
    protected final PhotonPoseEstimator poseEstimator;
    protected final CameraConfig config;

    private boolean disabled = true;
    private double lastTargetTimestamp = Double.NEGATIVE_INFINITY;
    private TargetObservation heldTarget = TargetObservation.EMPTY;
    private TagObservation[] heldTags = new TagObservation[0];

    public VisionIOPhotonVision(CameraConfig config) {
        this.config = config;
        this.camera = new PhotonCamera(config.name());
        this.poseEstimator = new PhotonPoseEstimator(Constants.FIELD, config.robotToCamera());
    }

    @Override
    public void setRobotOrientation(Rotation2d heading, AngularVelocity yawRate) {
        poseEstimator.addHeadingData(Timer.getTimestamp(), heading);
    }

    @Override
    public void setDisabledMode(boolean disabled) {
        this.disabled = disabled;
    }

    @Override
    public void setPipelineIndex(int index) {
        camera.setPipelineIndex(index);
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        inputs.connected = camera.isConnected();

        var tagIds = new HashSet<Integer>();
        var poseObservations = new ArrayList<PoseObservation>();

        var results = camera.getAllUnreadResults();
        PhotonPipelineResult latestResult = null;

        for (var result : results) {
            latestResult = result;
            for (var target : result.getTargets()) {
                if (target.getFiducialId() >= 0) {
                    tagIds.add(target.getFiducialId());
                }
            }

            if (!result.hasTargets()) {
                continue;
            }

            // 1. Multi-tag coprocessor PnP (most accurate, no reflection flips).
            var estimate = poseEstimator.estimateCoprocMultiTagPose(result);
            var type = PoseObservationType.PHOTONVISION_MULTITAG;
            var ambiguity = 0.0;

            // 2. Single-tag gyro-constrained trig solve while enabled.
            if (estimate.isEmpty() && !disabled) {
                estimate = poseEstimator.estimatePnpDistanceTrigSolvePose(result);
                type = PoseObservationType.PHOTONVISION_TRIG;
                ambiguity = 0.0;
            }

            // 3. Fallback: unconstrained lowest-ambiguity single-tag PnP (filtered in Vision).
            if (estimate.isEmpty()) {
                estimate = poseEstimator.estimateLowestAmbiguityPose(result);
                type = PoseObservationType.PHOTONVISION_SINGLE_TAG;
                ambiguity = result.getBestTarget().getPoseAmbiguity();
            }

            if (estimate.isPresent()) {
                var est = estimate.get();
                var fieldedCount = 0;
                var totalDistance = 0.0;
                for (var target : est.targetsUsed) {
                    if (Constants.FIELD.getTagPose(target.getFiducialId()).isPresent()) {
                        fieldedCount++;
                        totalDistance += target.getBestCameraToTarget().getTranslation().getNorm();
                    }
                }
                if (fieldedCount > 0) {
                    poseObservations.add(
                            new PoseObservation(
                                    est.timestampSeconds,
                                    est.estimatedPose,
                                    ambiguity,
                                    fieldedCount,
                                    totalDistance / fieldedCount,
                                    type));
                }
            }
        }

        var now = Timer.getTimestamp();
        if (latestResult != null) {
            updateHeldTargets(latestResult, now);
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

    private void updateHeldTargets(PhotonPipelineResult latest, double now) {
        if (!latest.hasTargets()) {
            heldTarget = TargetObservation.EMPTY;
            heldTags = new TagObservation[0];
            lastTargetTimestamp = Double.NEGATIVE_INFINITY;
            return;
        }

        var best = latest.getBestTarget();
        heldTarget =
                new TargetObservation(
                        true,
                        best.getFiducialId(),
                        Rotation2d.fromDegrees(best.getYaw()),
                        Rotation2d.fromDegrees(best.getPitch()));

        var tags = new ArrayList<TagObservation>();
        for (var t : latest.getTargets()) {
            if (t.getFiducialId() >= 0) {
                tags.add(
                        new TagObservation(
                                t.getFiducialId(),
                                Rotation2d.fromDegrees(t.getYaw()),
                                Rotation2d.fromDegrees(t.getPitch()),
                                t.getBestCameraToTarget().getTranslation().getNorm(),
                                t.getArea(),
                                t.getPoseAmbiguity()));
            }
        }
        heldTags = tags.toArray(TagObservation[]::new);
        lastTargetTimestamp = now;
    }

    @Override
    public void close() {
        camera.close();
    }
}
