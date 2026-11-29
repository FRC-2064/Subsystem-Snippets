package frc.robot.subsystems.vision;

import static frc.robot.subsystems.vision.VisionConstants.*;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RadiansPerSecond;

import frc.robot.Constants;
import frc.robot.subsystems.vision.VisionConstants.CameraConfig;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import frc.robot.subsystems.vision.VisionIO.TagObservation;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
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
 * Multi-camera AprilTag localization and targeting subsystem supporting Limelight 4 and Luma
 * (PhotonVision) cameras uniformly.
 *
 * <p>All filtering, dynamic standard-deviation scaling, AdvantageKit logging, and disconnect alerts
 * happen here rather than inside individual camera drivers, making every decision consistent across
 * camera types and 100% replayable via AdvantageKit Replay Watch.
 *
 * <p>Registered as a periodic callback on {@link Scheduler#getDefault()} rather than an exclusive
 * {@code Mechanism} so pose fusion runs continuously while any number of aiming or lineup commands
 * read live vision data concurrently.
 */
public class Vision implements AutoCloseable {
  /** Destination for accepted pose measurements (typically {@code drive::addVisionMeasurement}). */
  @FunctionalInterface
  public interface VisionConsumer {
    void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }

  /** A live camera observation of a specific AprilTag, paired with the observing camera's mount. */
  public record LiveTagObservation(
      int cameraIndex, String cameraName, Transform3d robotToCamera, TagObservation observation) {}

  private final VisionConsumer consumer;
  private final Supplier<Pose2d> robotPoseSupplier;
  private final Supplier<AngularVelocity> yawRateSupplier;
  private final List<CameraConfig> configs;
  private final VisionIO[] ios;
  private final VisionIOInputsAutoLogged[] inputs;
  private final Alert[] disconnectedAlerts;

  private boolean odometryFusionEnabled = true;
  private Pose2d latestAcceptedPose = null;
  private double latestAcceptedTimestamp = Double.NEGATIVE_INFINITY;

  /**
   * Creates the vision subsystem with explicit IO instances (one per entry in {@code configs}).
   *
   * @param consumer pose estimator consumer (e.g. {@code drive::addVisionMeasurement})
   * @param robotPoseSupplier current estimated robot pose (used for orientation feedback and 3D
   *     camera logging)
   * @param yawRateSupplier current robot angular velocity (used to reject high-spin MT2/trig
   *     solves)
   * @param configs camera configurations matching {@code ios} in order
   * @param ios hardware, sim, or replay IO instances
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
      String name = this.configs.get(i).name();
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
   * Builds the appropriate {@link VisionIO} array for the current {@link Constants.Mode} from a
   * list of camera configurations.
   */
  public static VisionIO[] createIOs(
      List<CameraConfig> configs, Constants.Mode mode, Supplier<Pose2d> simPoseSupplier) {
    VisionIO[] ios = new VisionIO[configs.size()];
    for (int i = 0; i < configs.size(); i++) {
      CameraConfig config = configs.get(i);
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

  private void periodic() {
    Pose2d robotPose = robotPoseSupplier.get();
    AngularVelocity yawRate = yawRateSupplier.get();
    boolean disabled = RobotState.isDisabled();

    // 1. Push robot orientation + disabled state and read all unread camera frames.
    int connectedCount = 0;
    Pose3d robotPose3d = new Pose3d(robotPose);
    Pose3d[] cameraPoses3d = new Pose3d[ios.length];

    for (int i = 0; i < ios.length; i++) {
      CameraConfig config = configs.get(i);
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

    // 2. Filter observations, compute std devs, log diagnostics, and fuse accepted poses.
    List<Pose3d> allTagPoses = new ArrayList<>();
    List<Pose3d> allRobotPoses = new ArrayList<>();
    List<Pose3d> allRobotPosesAccepted = new ArrayList<>();
    List<Pose3d> allRobotPosesRejected = new ArrayList<>();

    for (int i = 0; i < ios.length; i++) {
      CameraConfig config = configs.get(i);
      VisionIOInputsAutoLogged camInputs = inputs[i];

      List<Pose3d> tagPoses = new ArrayList<>();
      List<Pose3d> robotPoses = new ArrayList<>();
      List<Pose3d> robotPosesAccepted = new ArrayList<>();
      List<Pose3d> robotPosesRejected = new ArrayList<>();

      for (int tagId : camInputs.tagIds) {
        Constants.FIELD.getTagPose(tagId).ifPresent(tagPoses::add);
      }

      for (PoseObservation obs : camInputs.poseObservations) {
        robotPoses.add(obs.pose());

        if (shouldReject(obs, yawRate)) {
          robotPosesRejected.add(obs.pose());
          continue;
        }

        robotPosesAccepted.add(obs.pose());
        latestAcceptedPose = obs.pose().toPose2d();
        latestAcceptedTimestamp = obs.timestamp();

        if (odometryFusionEnabled) {
          Matrix<N3, N1> stdDevs = computeStdDevs(obs, config.stdDevFactor(), disabled);
          consumer.accept(obs.pose().toPose2d(), obs.timestamp(), stdDevs);
        }
      }

      String prefix = "Vision/" + config.name();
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
    Logger.recordOutput("Vision/ConnectedCameraCount", connectedCount);
    Logger.recordOutput("Vision/OdometryFusionEnabled", odometryFusionEnabled);
    Logger.recordOutput("Vision/Summary/TagPoses", allTagPoses.toArray(Pose3d[]::new));
    Logger.recordOutput("Vision/Summary/RobotPoses", allRobotPoses.toArray(Pose3d[]::new));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesAccepted", allRobotPosesAccepted.toArray(Pose3d[]::new));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesRejected", allRobotPosesRejected.toArray(Pose3d[]::new));
  }

  /** Unified rejection gate applied identically across LL4, Luma, and Sim observations. */
  static boolean shouldReject(PoseObservation obs, AngularVelocity yawRate) {
    if (obs.tagCount() <= 0 || obs.pose() == null) {
      return true;
    }

    boolean gyroConstrained = isGyroConstrained(obs.type());

    // Unconstrained single-tag PnP must have low ambiguity and stay within single-tag range.
    if (obs.tagCount() == 1 && !gyroConstrained) {
      if (obs.ambiguity() < 0.0 || obs.ambiguity() > MAX_AMBIGUITY) {
        return true;
      }
      if (obs.averageTagDistance() > MAX_SINGLE_TAG_DISTANCE.in(Meters)) {
        return true;
      }
    }

    // Reject distant observations for any solver.
    if (obs.averageTagDistance() > MAX_AVG_TAG_DISTANCE.in(Meters)) {
      return true;
    }

    // Reject gyro-constrained solves while spinning rapidly (timestamp skew -> lateral jump).
    if (gyroConstrained
        && Math.abs(yawRate.in(RadiansPerSecond))
            > MAX_GYRO_CONSTRAINED_YAW_RATE.in(RadiansPerSecond)) {
      return true;
    }

    // Reject 3D solves floating off the floor or outside the field perimeter.
    if (Math.abs(obs.pose().getZ()) > MAX_Z_ERROR.in(Meters)) {
      return true;
    }
    double border = FIELD_BORDER_MARGIN.in(Meters);
    double x = obs.pose().getX();
    double y = obs.pose().getY();
    return x < -border
        || x > Constants.FIELD.getFieldLength() + border
        || y < -border
        || y > Constants.FIELD.getFieldWidth() + border;
  }

  /** Continuous distance-squared / tag-count standard deviation model. */
  static Matrix<N3, N1> computeStdDevs(
      PoseObservation obs, double cameraStdDevFactor, boolean disabled) {
    double stdDevFactor = Math.pow(Math.max(obs.averageTagDistance(), 0.25), 2.0) / obs.tagCount();
    double linearStdDev = LINEAR_STD_DEV_BASELINE * stdDevFactor * cameraStdDevFactor;
    double angularStdDev = ANGULAR_STD_DEV_BASELINE * stdDevFactor * cameraStdDevFactor;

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
    return type == PoseObservationType.MEGATAG_2 || type == PoseObservationType.PHOTONVISION_TRIG;
  }

  // ---- Query & control API ----

  /** Enables or disables feeding accepted poses into the drivetrain pose estimator. */
  public void setOdometryFusionEnabled(boolean enabled) {
    this.odometryFusionEnabled = enabled;
  }

  public boolean isOdometryFusionEnabled() {
    return odometryFusionEnabled;
  }

  /** Returns the field pose of an AprilTag from {@link Constants#FIELD}. */
  public Optional<Pose3d> getTagPose(int tagId) {
    return Constants.FIELD.getTagPose(tagId);
  }

  /**
   * Returns the closest live camera observation of a specific AprilTag across all connected
   * cameras.
   */
  public Optional<LiveTagObservation> getLiveTag(int tagId) {
    LiveTagObservation best = null;
    for (int i = 0; i < inputs.length; i++) {
      if (!inputs[i].connected) {
        continue;
      }
      for (TagObservation tag : inputs[i].tagObservations) {
        if (tag.fiducialId() == tagId
            && (best == null || tag.distanceMeters() < best.observation().distanceMeters())) {
          CameraConfig cfg = configs.get(i);
          best = new LiveTagObservation(i, cfg.name(), cfg.robotToCamera(), tag);
        }
      }
    }
    return Optional.ofNullable(best);
  }

  /** Returns the live observation of {@code tagId} from one named camera, if currently visible. */
  public Optional<LiveTagObservation> getLiveTag(int tagId, String cameraName) {
    for (int i = 0; i < configs.size(); i++) {
      if (configs.get(i).name().equals(cameraName) && inputs[i].connected) {
        for (TagObservation tag : inputs[i].tagObservations) {
          if (tag.fiducialId() == tagId) {
            return Optional.of(
                new LiveTagObservation(i, cameraName, configs.get(i).robotToCamera(), tag));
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
      for (TagObservation tag : inputs[i].tagObservations) {
        if (best == null || tag.distanceMeters() < best.observation().distanceMeters()) {
          CameraConfig cfg = configs.get(i);
          best = new LiveTagObservation(i, cfg.name(), cfg.robotToCamera(), tag);
        }
      }
    }
    return Optional.ofNullable(best);
  }

  /**
   * Finds the nearest AprilTag ID on the field to {@code robotPose}. Pass candidate tag IDs (e.g.
   * alliance reef tags) to restrict the search, or pass none to search all tags on {@link
   * Constants#FIELD}.
   */
  public Optional<Integer> getNearestFieldTagId(Pose2d robotPose, int... candidateTagIds) {
    if (candidateTagIds != null && candidateTagIds.length > 0) {
      int bestId = -1;
      double bestDist = Double.POSITIVE_INFINITY;
      for (int id : candidateTagIds) {
        Optional<Pose3d> tagPose = Constants.FIELD.getTagPose(id);
        if (tagPose.isEmpty()) {
          continue;
        }
        double dist =
            tagPose.get().toPose2d().getTranslation().getDistance(robotPose.getTranslation());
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
   * Returns the most recently accepted vision pose if it was seen within {@code maxAgeSeconds},
   * useful for one-shot pre-match pose seeding.
   */
  public Optional<Pose2d> getLatestAcceptedPose(double maxAgeSeconds) {
    if (latestAcceptedPose == null
        || (Timer.getTimestamp() - latestAcceptedTimestamp) > maxAgeSeconds) {
      return Optional.empty();
    }
    return Optional.of(latestAcceptedPose);
  }

  public boolean hasTarget() {
    for (VisionIOInputsAutoLogged camInputs : inputs) {
      if (camInputs.connected && camInputs.latestTarget.valid()) {
        return true;
      }
    }
    return false;
  }

  public int getConnectedCameraCount() {
    int count = 0;
    for (VisionIOInputsAutoLogged camInputs : inputs) {
      if (camInputs.connected) {
        count++;
      }
    }
    return count;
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
    for (VisionIO io : ios) {
      io.setPriorityTagId(tagId);
    }
  }

  public void clearPriorityTagId() {
    for (VisionIO io : ios) {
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
