package frc.robot.subsystems.vision;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.AngularVelocity;

/**
 * Hardware abstraction for a single vision camera (Limelight 4, Luma PhotonVision, or simulation).
 *
 * <p>Implementations only read unread camera frames into {@link VisionIOInputs}. All pose
 * filtering, standard deviation scaling, logging, and alerts live in {@link Vision} so every camera
 * backend behaves identically and every decision is replayable in AdvantageKit. The default methods
 * are no-ops, forming the replay IO.
 */
public interface VisionIO extends AutoCloseable {
  @AutoLog
  class VisionIOInputs {
    public boolean connected = false;
    public TargetObservation latestTarget = TargetObservation.EMPTY;
    public TagObservation[] tagObservations = new TagObservation[0];
    public PoseObservation[] poseObservations = new PoseObservation[0];
    public int[] tagIds = new int[0];
  }

  /**
   * Primary target angles from the latest camera frame (camera optical convention: +tx is target to
   * the right of camera center, +ty is target above camera center).
   */
  record TargetObservation(boolean valid, int fiducialId, Rotation2d tx, Rotation2d ty) {
    public static final TargetObservation EMPTY =
        new TargetObservation(false, -1, Rotation2d.ZERO, Rotation2d.ZERO);
  }

  /**
   * Per-tag observation from the latest camera frame, used for tag-specific visual servoing and
   * distance checks.
   *
   * @param fiducialId AprilTag ID
   * @param tx horizontal angle from camera optical axis (+ = right of center)
   * @param ty vertical angle from camera optical axis (+ = above center)
   * @param distanceMeters 3D distance from camera optical center to the tag, in meters
   * @param areaPercent tag area as a percentage of image area (0–100)
   * @param ambiguity single-tag PnP pose ambiguity (0–1, or -1 if unavailable)
   */
  record TagObservation(
      int fiducialId,
      Rotation2d tx,
      Rotation2d ty,
      double distanceMeters,
      double areaPercent,
      double ambiguity) {}

  /**
   * A single robot-pose solve from one unread camera frame.
   *
   * @param timestamp FPGA timestamp in seconds, latency-compensated to frame capture time
   * @param pose 3D robot pose in WPILib blue-alliance field coordinates
   * @param ambiguity single-tag PnP ambiguity (0.0 for multi-tag or gyro-constrained solves)
   * @param tagCount number of fielded AprilTags contributing to this solve
   * @param averageTagDistance mean 3D distance from the camera to the contributing tags, in meters
   * @param type solver algorithm that produced this pose
   */
  record PoseObservation(
      double timestamp,
      Pose3d pose,
      double ambiguity,
      int tagCount,
      double averageTagDistance,
      PoseObservationType type) {}

  /** Algorithm that produced a {@link PoseObservation}. */
  enum PoseObservationType {
    /** Limelight MegaTag1 (3D PnP, independent of gyro). */
    MEGATAG_1,
    /** Limelight MegaTag2 (gyro-constrained, ambiguity-free X/Y; heading must not be re-fused). */
    MEGATAG_2,
    /** PhotonVision coprocessor multi-tag PnP solve. */
    PHOTONVISION_MULTITAG,
    /** PhotonVision unconstrained single-tag PnP solve. */
    PHOTONVISION_SINGLE_TAG,
    /** PhotonVision gyro-constrained single-tag PnP distance + trig solve (MT2 equivalent). */
    PHOTONVISION_TRIG
  }

  /** Reads all unread frames from the camera and populates {@code inputs}. */
  default void updateInputs(VisionIOInputs inputs) {}

  /**
   * Publishes the robot's current field-relative heading and yaw rate to the camera/estimator for
   * gyro-constrained solvers (MegaTag2 on LL4, PnP-distance-trig on PhotonVision).
   */
  default void setRobotOrientation(Rotation2d heading, AngularVelocity yawRate) {}

  /**
   * Notifies the camera when the robot enters or leaves Disabled. Limelight 4 uses this to seed its
   * internal IMU and throttle frame rate while disabled, then switch to 1 kHz IMU assist at full
   * frame rate when enabled.
   */
  default void setDisabledMode(boolean disabled) {}

  /**
   * Switches the camera's active pipeline index (e.g., AprilTag vs. game-piece neural detector).
   */
  default void setPipelineIndex(int index) {}

  /** Hints the camera to prioritize a specific AprilTag ID in 2D/target sorting. */
  default void setPriorityTagId(int tagId) {}

  /** Clears any priority AprilTag override. */
  default void clearPriorityTagId() {}

  @Override
  default void close() {}
}
