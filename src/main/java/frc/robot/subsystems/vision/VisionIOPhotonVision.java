package frc.robot.subsystems.vision;

import static frc.robot.subsystems.vision.VisionConstants.TARGET_HOLD_TIME;
import static org.wpilib.units.Units.Seconds;

import frc.robot.Constants;
import frc.robot.subsystems.vision.VisionConstants.CameraConfig;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.AngularVelocity;

/**
 * PhotonVision implementation of {@link VisionIO} for Luma P1/P2 (or any PhotonVision camera).
 *
 * <p>Pose estimation priority per unread frame:
 *
 * <ol>
 *   <li>Coprocessor Multi-Tag PnP ({@link PoseObservationType#PHOTONVISION_MULTITAG}) when two or
 *       more fielded AprilTags are visible.
 *   <li>Gyro-constrained PnP-Distance-Trig ({@link PoseObservationType#PHOTONVISION_TRIG}) for
 *       single-tag solves while enabled — PhotonVision's MegaTag2 equivalent, immune to single-tag
 *       reflection flips.
 *   <li>Lowest-ambiguity single-tag PnP ({@link PoseObservationType#PHOTONVISION_SINGLE_TAG}) when
 *       disabled or if heading history isn't populated yet (ambiguity-filtered in {@link Vision}).
 * </ol>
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

    Set<Integer> tagIds = new HashSet<>();
    List<PoseObservation> poseObservations = new ArrayList<>();

    List<PhotonPipelineResult> results = camera.getAllUnreadResults();
    PhotonPipelineResult latestResult = null;

    for (PhotonPipelineResult result : results) {
      latestResult = result;
      for (PhotonTrackedTarget target : result.getTargets()) {
        if (target.getFiducialId() >= 0) {
          tagIds.add(target.getFiducialId());
        }
      }

      if (!result.hasTargets()) {
        continue;
      }

      // 1. Multi-tag coprocessor PnP (highest accuracy, no reflection flip)
      Optional<EstimatedRobotPose> estimate = poseEstimator.estimateCoprocMultiTagPose(result);
      PoseObservationType type = PoseObservationType.PHOTONVISION_MULTITAG;
      double ambiguity = 0.0;

      // 2. Single-tag gyro-constrained trig solve (MegaTag2 equivalent) while enabled
      if (estimate.isEmpty() && !disabled) {
        estimate = poseEstimator.estimatePnpDistanceTrigSolvePose(result);
        type = PoseObservationType.PHOTONVISION_TRIG;
        ambiguity = 0.0;
      }

      // 3. Fallback: unconstrained lowest-ambiguity single-tag PnP (filtered in Vision.java)
      if (estimate.isEmpty()) {
        estimate = poseEstimator.estimateLowestAmbiguityPose(result);
        type = PoseObservationType.PHOTONVISION_SINGLE_TAG;
        ambiguity = result.getBestTarget().getPoseAmbiguity();
      }

      if (estimate.isPresent()) {
        EstimatedRobotPose est = estimate.get();
        int fieldedCount = 0;
        double totalDistance = 0.0;
        for (PhotonTrackedTarget target : est.targetsUsed) {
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

    double now = Timer.getTimestamp();
    if (latestResult != null) {
      updateHeldTargets(latestResult, now);
    } else if (!inputs.connected || (now - lastTargetTimestamp) > TARGET_HOLD_TIME.in(Seconds)) {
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

    PhotonTrackedTarget best = latest.getBestTarget();
    heldTarget =
        new TargetObservation(
            true,
            best.getFiducialId(),
            Rotation2d.fromDegrees(best.getYaw()),
            Rotation2d.fromDegrees(best.getPitch()));

    List<TagObservation> tags = new ArrayList<>();
    for (PhotonTrackedTarget t : latest.getTargets()) {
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
