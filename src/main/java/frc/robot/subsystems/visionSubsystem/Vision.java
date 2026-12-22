package frc.robot.subsystems.visionSubsystem;

import static frc.robot.subsystems.visionSubsystem.VisionConstants.Cameras.*;
import static frc.robot.subsystems.visionSubsystem.VisionConstants.Filtering.*;
import static frc.robot.subsystems.visionSubsystem.VisionConstants.StdDevs.*;
import static org.wpilib.units.Units.*;

import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.subsystems.driveSubsystem.Drive;
import frc.robot.subsystems.visionSubsystem.VisionConstants.CameraConfig;
import frc.robot.subsystems.visionSubsystem.VisionIO.PoseObservation;
import frc.robot.subsystems.visionSubsystem.VisionIO.PoseObservationType;
import frc.robot.subsystems.visionSubsystem.VisionIO.TagObservation;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * All four cameras can see the same tag. We check each measurement before we give it to the drive.
 * This runs every loop, even while the driver has a button held to line up.
 */
public class Vision implements AutoCloseable {
    // TYPES

    /** Destination for accepted pose measurements (usually {@code drive::addVisionMeasurement}). */
    @FunctionalInterface
    public interface VisionConsumer {
        void accept(
                Pose2d visionRobotPoseMeters,
                double timestampSeconds,
                Matrix<N3, N1> visionMeasurementStdDevs);
    }

    /** A live tag sighting paired with the camera mount that saw it. */
    public record LiveTagObservation(
            int cameraIndex,
            String cameraName,
            Transform3d robotToCamera,
            TagObservation observation) {}

    // HARDWARE AND STATE

    private final VisionConsumer consumer;
    private final Supplier<Pose2d> robotPoseSupplier;
    private final Supplier<AngularVelocity> yawRateSupplier;
    private final List<CameraConfig> configs;
    private final VisionIO[] ios;
    private final VisionIOInputsAutoLogged[] inputs;
    private final Alert[] disconnectedAlerts;

    @AutoLogOutput(key = "Vision/OdometryFusionEnabled")
    private boolean odometryFusionEnabled = true;

    @AutoLogOutput(key = "Vision/ConnectedCameraCount")
    private int connectedCameraCount = 0;

    private Pose2d latestAcceptedPose = null;
    private double latestAcceptedTimestamp = Double.NEGATIVE_INFINITY;

    // CONSTRUCTION

    /**
     * Creates vision for the current mode using the camera roster in {@link
     * VisionConstants.Cameras#CAMERAS} and wires pose fusion into {@code drive}.
     */
    public static Vision create(Mode mode, Drive drive) {
        return new Vision(
                drive::addVisionMeasurement,
                drive::getPose,
                drive::getYawRate,
                CAMERAS,
                createIOs(CAMERAS, mode, drive::getSimPose));
    }

    /**
     * Builds the subsystem with explicit IO instances (one per entry in {@code configs}, in order).
     */
    public Vision(
            VisionConsumer consumer,
            Supplier<Pose2d> robotPoseSupplier,
            Supplier<AngularVelocity> yawRateSupplier,
            List<CameraConfig> configs,
            VisionIO... ios) {
        if (configs.size() != ios.length) {
            throw new IllegalArgumentException(
                    "Camera config count ("
                            + configs.size()
                            + ") must match VisionIO count ("
                            + ios.length
                            + ")");
        }
        this.consumer = consumer;
        this.robotPoseSupplier = robotPoseSupplier;
        this.yawRateSupplier = yawRateSupplier;
        this.configs = List.copyOf(configs);
        this.ios = ios;
        this.inputs = new VisionIOInputsAutoLogged[ios.length];
        this.disconnectedAlerts = new Alert[ios.length];

        for (int i = 0; i < ios.length; i++) {
            this.inputs[i] = new VisionIOInputsAutoLogged();
            var name = this.configs.get(i).name();
            this.disconnectedAlerts[i] =
                    new Alert(
                            "Vision",
                            "vision-disconnected-" + name,
                            "Vision camera '" + name + "' is disconnected.",
                            Level.MEDIUM);
        }

        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    /**
     * Builds one {@link VisionIO} per configured camera: hardware drivers on the robot,
     * PhotonVision sim in simulation, and empty no-op IOs in replay.
     */
    public static VisionIO[] createIOs(
            List<CameraConfig> configs, Mode mode, Supplier<Pose2d> simPoseSupplier) {
        var ios = new VisionIO[configs.size()];
        for (int i = 0; i < configs.size(); i++) {
            var config = configs.get(i);
            ios[i] =
                    switch (mode) {
                        case REAL ->
                                switch (config.type()) {
                                    case LIMELIGHT_4 -> new VisionIOLimelight(config);
                                    case PHOTONVISION -> new VisionIOPhotonVision(config);
                                };
                        case SIM -> new VisionIOPhotonVisionSim(config, simPoseSupplier);
                        case REPLAY -> new VisionIO() {};
                    };
        }
        return ios;
    }

    // PERIODIC

    private void periodic() {
        var robotPose = robotPoseSupplier.get();
        var yawRate = yawRateSupplier.get();
        var disabled = RobotState.isDisabled();

        var connectedCount = 0;
        var robotPose3d = new Pose3d(robotPose);
        var cameraPoses3d = new Pose3d[ios.length];

        for (int i = 0; i < ios.length; i++) {
            var config = configs.get(i);
            ios[i].setDisabledMode(disabled);
            ios[i].setRobotOrientation(robotPose.getRotation(), yawRate);
            ios[i].updateInputs(inputs[i]);
            Logger.processInputs("Vision/" + config.name(), inputs[i]);

            disconnectedAlerts[i].set(!inputs[i].connected);
            if (inputs[i].connected) {
                connectedCount++;
            }
            cameraPoses3d[i] = robotPose3d.plus(config.robotToCamera());
        }
        connectedCameraCount = connectedCount;

        var allTagPoses = new ArrayList<Pose3d>();
        var allRobotPoses = new ArrayList<Pose3d>();
        var allRobotPosesAccepted = new ArrayList<Pose3d>();
        var allRobotPosesRejected = new ArrayList<Pose3d>();

        for (int i = 0; i < ios.length; i++) {
            var config = configs.get(i);
            var camInputs = inputs[i];

            var tagPoses = new ArrayList<Pose3d>();
            var robotPoses = new ArrayList<Pose3d>();
            var robotPosesAccepted = new ArrayList<Pose3d>();
            var robotPosesRejected = new ArrayList<Pose3d>();

            for (int tagId : camInputs.tagIds) {
                Constants.FIELD.getTagPose(tagId).ifPresent(tagPoses::add);
            }

            for (var obs : camInputs.poseObservations) {
                robotPoses.add(obs.pose());

                if (shouldReject(obs, yawRate)) {
                    robotPosesRejected.add(obs.pose());
                    continue;
                }

                robotPosesAccepted.add(obs.pose());
                // The last camera in the list might have taken its picture first.
                if (obs.timestamp() > latestAcceptedTimestamp) {
                    latestAcceptedPose = obs.pose().toPose2d();
                    latestAcceptedTimestamp = obs.timestamp();
                }

                if (odometryFusionEnabled) {
                    var stdDevs = computeStdDevs(obs, config.stdDevFactor(), disabled);
                    consumer.accept(obs.pose().toPose2d(), obs.timestamp(), stdDevs);
                }
            }

            var prefix = "Vision/" + config.name();
            Logger.recordOutput(prefix + "/TagPoses", tagPoses.toArray(Pose3d[]::new));
            Logger.recordOutput(prefix + "/RobotPoses", robotPoses.toArray(Pose3d[]::new));
            Logger.recordOutput(
                    prefix + "/RobotPosesAccepted", robotPosesAccepted.toArray(Pose3d[]::new));
            Logger.recordOutput(
                    prefix + "/RobotPosesRejected", robotPosesRejected.toArray(Pose3d[]::new));

            allTagPoses.addAll(tagPoses);
            allRobotPoses.addAll(robotPoses);
            allRobotPosesAccepted.addAll(robotPosesAccepted);
            allRobotPosesRejected.addAll(robotPosesRejected);
        }

        Logger.recordOutput("Vision/CameraPoses", cameraPoses3d);
        Logger.recordOutput("Vision/Summary/TagPoses", allTagPoses.toArray(Pose3d[]::new));
        Logger.recordOutput("Vision/Summary/RobotPoses", allRobotPoses.toArray(Pose3d[]::new));
        Logger.recordOutput(
                "Vision/Summary/RobotPosesAccepted", allRobotPosesAccepted.toArray(Pose3d[]::new));
        Logger.recordOutput(
                "Vision/Summary/RobotPosesRejected", allRobotPosesRejected.toArray(Pose3d[]::new));
    }

    // FILTERING

    /** Shared rejection check used for every Limelight, Luma, and simulated observation. */
    static boolean shouldReject(PoseObservation obs, AngularVelocity yawRate) {
        if (obs.tagCount() <= 0 || obs.pose() == null) {
            return true;
        }

        var gyroConstrained = isGyroConstrained(obs.type());

        // Unconstrained single-tag PnP can flip or drift at long range.
        if (obs.tagCount() == 1 && !gyroConstrained) {
            if (obs.ambiguity() < 0.0 || obs.ambiguity() > MAX_AMBIGUITY) {
                return true;
            }
            if (obs.averageTagDistance() > MAX_SINGLE_TAG_DISTANCE.in(Meters)) {
                return true;
            }
        }

        if (obs.averageTagDistance() > MAX_AVG_TAG_DISTANCE.in(Meters)) {
            return true;
        }

        // Fast spins magnify small timestamp skew into sideways jumps on MT2 and trig solves.
        if (gyroConstrained
                && Math.abs(yawRate.in(RadiansPerSecond))
                        > MAX_GYRO_CONSTRAINED_YAW_RATE.in(RadiansPerSecond)) {
            return true;
        }

        // Reject poses floating off the floor or sitting outside the field border.
        if (Math.abs(obs.pose().getZ()) > MAX_Z_ERROR.in(Meters)) {
            return true;
        }
        var border = FIELD_BORDER_MARGIN.in(Meters);
        var x = obs.pose().getX();
        var y = obs.pose().getY();
        return x < -border
                || x > Constants.FIELD.getFieldLength() + border
                || y < -border
                || y > Constants.FIELD.getFieldWidth() + border;
    }

    /** Scales pose uncertainty with distance squared divided by tag count. */
    static Matrix<N3, N1> computeStdDevs(
            PoseObservation obs, double cameraStdDevFactor, boolean disabled) {
        double stdDevFactor =
                Math.pow(Math.max(obs.averageTagDistance(), 0.25), 2.0) / obs.tagCount();
        var linearStdDev = LINEAR_STD_DEV_BASELINE * stdDevFactor * cameraStdDevFactor;
        var angularStdDev = ANGULAR_STD_DEV_BASELINE * stdDevFactor * cameraStdDevFactor;

        if (obs.type() == PoseObservationType.MEGATAG_2) {
            linearStdDev *= LINEAR_STD_DEV_MEGATAG2_FACTOR;
            angularStdDev = Double.POSITIVE_INFINITY;
        } else if (obs.type() == PoseObservationType.PHOTONVISION_TRIG) {
            linearStdDev *= LINEAR_STD_DEV_TRIG_FACTOR;
            angularStdDev = Double.POSITIVE_INFINITY;
        } else if (obs.tagCount() == 1 || (!disabled && !FUSE_VISION_HEADING_WHILE_ENABLED)) {
            angularStdDev = Double.POSITIVE_INFINITY;
        }

        return VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev);
    }

    private static boolean isGyroConstrained(PoseObservationType type) {
        return type == PoseObservationType.MEGATAG_2
                || type == PoseObservationType.PHOTONVISION_TRIG;
    }

    // QUERIES AND CONTROL

    /** Turns feeding accepted vision poses into drivetrain odometry on or off. */
    public void setOdometryFusionEnabled(boolean enabled) {
        this.odometryFusionEnabled = enabled;
    }

    public boolean isOdometryFusionEnabled() {
        return odometryFusionEnabled;
    }

    /** Looks up an AprilTag's 3D pose on {@link Constants#FIELD}. */
    public Optional<Pose3d> getTagPose(int tagId) {
        return Constants.FIELD.getTagPose(tagId);
    }

    /** Returns the closest live sighting of {@code tagId} across all connected cameras. */
    public Optional<LiveTagObservation> getLiveTag(int tagId) {
        LiveTagObservation best = null;
        for (int i = 0; i < inputs.length; i++) {
            if (!inputs[i].connected) {
                continue;
            }
            for (var tag : inputs[i].tagObservations) {
                if (tag.fiducialId() == tagId
                        && (best == null
                                || tag.distanceMeters() < best.observation().distanceMeters())) {
                    var cfg = configs.get(i);
                    best = new LiveTagObservation(i, cfg.name(), cfg.robotToCamera(), tag);
                }
            }
        }
        return Optional.ofNullable(best);
    }

    /** Returns the live sighting of {@code tagId} from one named camera, if visible. */
    public Optional<LiveTagObservation> getLiveTag(int tagId, String cameraName) {
        for (int i = 0; i < configs.size(); i++) {
            if (configs.get(i).name().equals(cameraName) && inputs[i].connected) {
                for (var tag : inputs[i].tagObservations) {
                    if (tag.fiducialId() == tagId) {
                        return Optional.of(
                                new LiveTagObservation(
                                        i, cameraName, configs.get(i).robotToCamera(), tag));
                    }
                }
            }
        }
        return Optional.empty();
    }

    /** Returns the closest currently visible AprilTag across all connected cameras. */
    public Optional<LiveTagObservation> getBestLiveTag() {
        LiveTagObservation best = null;
        for (int i = 0; i < inputs.length; i++) {
            if (!inputs[i].connected) {
                continue;
            }
            for (var tag : inputs[i].tagObservations) {
                if (best == null || tag.distanceMeters() < best.observation().distanceMeters()) {
                    var cfg = configs.get(i);
                    best = new LiveTagObservation(i, cfg.name(), cfg.robotToCamera(), tag);
                }
            }
        }
        return Optional.ofNullable(best);
    }

    /**
     * Finds the nearest AprilTag ID to {@code robotPose}. Pass candidate IDs (for example your
     * alliance's reef tags) to limit the search, or pass none to check every tag on the field.
     */
    public Optional<Integer> getNearestFieldTagId(Pose2d robotPose, int... candidateTagIds) {
        if (candidateTagIds != null && candidateTagIds.length > 0) {
            var bestId = -1;
            var bestDist = Double.POSITIVE_INFINITY;
            for (int id : candidateTagIds) {
                var tagPose = Constants.FIELD.getTagPose(id);
                if (tagPose.isEmpty()) {
                    continue;
                }
                double dist =
                        tagPose.get()
                                .toPose2d()
                                .getTranslation()
                                .getDistance(robotPose.getTranslation());
                if (dist < bestDist) {
                    bestDist = dist;
                    bestId = id;
                }
            }
            return bestId >= 0 ? Optional.of(bestId) : Optional.empty();
        }

        return Constants.FIELD.getTags().stream()
                .min(
                        Comparator.comparingDouble(
                                tag ->
                                        tag.getPose()
                                                .toPose2d()
                                                .getTranslation()
                                                .getDistance(robotPose.getTranslation())))
                .map(FieldTag::getID);
    }

    /**
     * Returns the latest accepted vision pose if it is newer than {@code maxAgeSeconds}. Useful for
     * resetting odometry before a match or after heavy wheel slip.
     */
    public Optional<Pose2d> getLatestAcceptedPose(double maxAgeSeconds) {
        if (latestAcceptedPose == null
                || (Timer.getTimestamp() - latestAcceptedTimestamp) > maxAgeSeconds) {
            return Optional.empty();
        }
        return Optional.of(latestAcceptedPose);
    }

    public boolean hasTarget() {
        for (var camInputs : inputs) {
            if (camInputs.connected && camInputs.latestTarget.valid()) {
                return true;
            }
        }
        return false;
    }

    public int getConnectedCameraCount() {
        return connectedCameraCount;
    }

    public boolean isCameraConnected(String cameraName) {
        for (int i = 0; i < configs.size(); i++) {
            if (configs.get(i).name().equals(cameraName)) {
                return inputs[i].connected;
            }
        }
        return false;
    }

    public void setPipelineIndex(String cameraName, int index) {
        for (int i = 0; i < configs.size(); i++) {
            if (configs.get(i).name().equals(cameraName)) {
                ios[i].setPipelineIndex(index);
            }
        }
    }

    public void setPriorityTagId(int tagId) {
        for (var io : ios) {
            io.setPriorityTagId(tagId);
        }
    }

    public void clearPriorityTagId() {
        for (var io : ios) {
            io.clearPriorityTagId();
        }
    }

    @Override
    public void close() {
        for (int i = 0; i < ios.length; i++) {
            ios[i].close();
            disconnectedAlerts[i].close();
        }
    }
}
