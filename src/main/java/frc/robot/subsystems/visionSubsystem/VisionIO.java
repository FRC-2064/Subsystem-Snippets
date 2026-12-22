package frc.robot.subsystems.visionSubsystem;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.AngularVelocity;

/**
 * Common interface for a single camera, whether it's a Limelight 4, a Luma running PhotonVision, or
 * a simulated camera. Each IO only reads unread frames into {@link VisionIOInputs}; all filtering,
 * standard deviation math, and alerts live in {@link Vision} so every camera works the same way and
 * replays cleanly in AdvantageKit.
 */
public interface VisionIO extends AutoCloseable {
    /** AdvantageKit generates VisionIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class VisionIOInputs {
        public boolean connected = false;
        public TargetObservation latestTarget = TargetObservation.EMPTY;
        public TagObservation[] tagObservations = new TagObservation[0];
        public PoseObservation[] poseObservations = new PoseObservation[0];
        public int[] tagIds = new int[0];
    }

    /**
     * Primary target angles from the latest frame (+tx is right of camera center, +ty is above
     * camera center).
     */
    record TargetObservation(boolean valid, int fiducialId, Rotation2d tx, Rotation2d ty) {
        public static final TargetObservation EMPTY =
                new TargetObservation(false, -1, Rotation2d.ZERO, Rotation2d.ZERO);
    }

    /**
     * One AprilTag from the latest frame, used for live visual servoing and distance checks. {@code
     * distanceMeters} is the 3D distance from the camera lens to the tag in meters.
     */
    record TagObservation(
            int fiducialId,
            Rotation2d tx,
            Rotation2d ty,
            double distanceMeters,
            double areaPercent,
            double ambiguity) {}

    /**
     * One robot-pose solve from an unread camera frame, timestamped to capture time in WPILib FPGA
     * seconds. {@code averageTagDistance} is in meters.
     */
    record PoseObservation(
            double timestamp,
            Pose3d pose,
            double ambiguity,
            int tagCount,
            double averageTagDistance,
            PoseObservationType type) {}

    /** Which solver produced a {@link PoseObservation}. */
    enum PoseObservationType {
        /** Limelight MegaTag1 (3D PnP, independent of the gyro). */
        MEGATAG_1,
        /** Limelight MegaTag2 (gyro-constrained X/Y; heading should not be re-fused). */
        MEGATAG_2,
        /** PhotonVision coprocessor multi-tag PnP solve. */
        PHOTONVISION_MULTITAG,
        /** PhotonVision unconstrained single-tag PnP solve. */
        PHOTONVISION_SINGLE_TAG,
        /** PhotonVision gyro-constrained single-tag distance + trig solve (MT2 equivalent). */
        PHOTONVISION_TRIG
    }

    /** Reads all unread frames from the camera into {@code inputs}. */
    default void updateInputs(VisionIOInputs inputs) {}

    /** Sends robot heading and yaw rate to the camera for gyro-constrained solves (MT2 / trig). */
    default void setRobotOrientation(Rotation2d heading, AngularVelocity yawRate) {}

    /**
     * Tells the camera if we are disabled. Limelight 4 uses this to seed its internal IMU and
     * throttle frames while disabled, then run at full speed when enabled.
     */
    default void setDisabledMode(boolean disabled) {}

    /** Switches the active camera pipeline (for example AprilTag vs. game-piece detection). */
    default void setPipelineIndex(int index) {}

    /** Asks the camera to prioritize a specific AprilTag ID when picking its primary target. */
    default void setPriorityTagId(int tagId) {}

    /** Clears any priority AprilTag override. */
    default void clearPriorityTagId() {}

    @Override
    default void close() {}
}
