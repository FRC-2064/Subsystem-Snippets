package frc.robot.subsystems.vision;

import static org.wpilib.units.Units.*;

import java.util.List;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.*;

/**
 * Vision configuration: camera roster (Luma PhotonVision + Limelight 4), filtering thresholds,
 * standard deviation scaling, and vision-assisted driving gains.
 *
 * <p>Copy this package into a season robot and update {@link #CAMERAS}, mount transforms, and
 * game-specific tag lists / offsets. All transforms use WPILib NWU robot space (+X forward, +Y
 * left, +Z up).
 */
public final class VisionConstants {
  private VisionConstants() {}

  /** Hardware backend for a camera entry in {@link #CAMERAS}. */
  public enum CameraType {
    /** Limelight 4 running Limelight OS 2027+ (LimelightLib 2). */
    LIMELIGHT_4,
    /** Luma P1/P2 (or any coprocessor) running PhotonVision. */
    PHOTONVISION
  }

  /** Simulation lens and noise profile for a camera. */
  public record SimConfig(
      int widthPx,
      int heightPx,
      Rotation2d diagonalFov,
      double calibAvgErrorPx,
      double calibStdDevPx,
      double fps,
      Time avgLatency,
      Time latencyStdDev) {
    /** Luma P1/P2 global-shutter OV9281 (1280x800, ~80 deg HFOV -> ~92 deg diagonal FOV). */
    public static final SimConfig LUMA_OV9281 =
        new SimConfig(
            1280,
            800,
            Rotation2d.fromDegrees(92.0),
            0.35,
            0.10,
            60.0,
            Milliseconds.of(25.0),
            Milliseconds.of(5.0));

    /** Limelight 4 global-shutter sensor (1280x800, ~82 deg HFOV -> ~94 deg diagonal FOV). */
    public static final SimConfig LIMELIGHT_4 =
        new SimConfig(
            1280,
            800,
            Rotation2d.fromDegrees(94.0),
            0.30,
            0.08,
            90.0,
            Milliseconds.of(20.0),
            Milliseconds.of(4.0));
  }

  /**
   * Configuration for a single physical camera mounted on the robot.
   *
   * @param name NetworkTables name configured in PhotonVision or the Limelight web UI
   * @param type hardware driver to instantiate on the real robot
   * @param robotToCamera transform from robot center on the floor to the camera optical center
   * @param stdDevFactor per-camera uncertainty multiplier (1.0 = baseline, higher = trust less)
   * @param sim lens/noise profile used in simulation
   */
  public record CameraConfig(
      String name,
      CameraType type,
      Transform3d robotToCamera,
      double stdDevFactor,
      SimConfig sim) {}

  // ---- Example camera roster (2064's 3 rear/corner Lumas + 1 front Limelight 4) ----

  public static final CameraConfig LEFT_LUMA =
      new CameraConfig(
          "luma-left",
          CameraType.PHOTONVISION,
          new Transform3d(
              new Translation3d(Inches.of(-11.62), Inches.of(11.81), Inches.of(7.84)),
              new Rotation3d(Degrees.of(0.0), Degrees.of(-15.0), Degrees.of(135.0))),
          1.0,
          SimConfig.LUMA_OV9281);

  public static final CameraConfig RIGHT_LUMA =
      new CameraConfig(
          "luma-right",
          CameraType.PHOTONVISION,
          new Transform3d(
              new Translation3d(Inches.of(-11.62), Inches.of(-11.81), Inches.of(7.84)),
              new Rotation3d(Degrees.of(0.0), Degrees.of(-15.0), Degrees.of(225.0))),
          1.0,
          SimConfig.LUMA_OV9281);

  public static final CameraConfig CENTER_LUMA =
      new CameraConfig(
          "luma-center",
          CameraType.PHOTONVISION,
          new Transform3d(
              new Translation3d(Inches.of(-12.56), Inches.of(1.45), Inches.of(11.34)),
              new Rotation3d(Degrees.of(0.0), Degrees.of(-10.0), Degrees.of(180.0))),
          1.1,
          SimConfig.LUMA_OV9281);

  public static final CameraConfig FRONT_LIMELIGHT =
      new CameraConfig(
          "limelight-front",
          CameraType.LIMELIGHT_4,
          new Transform3d(
              new Translation3d(Inches.of(11.50), Inches.of(0.0), Inches.of(9.50)),
              new Rotation3d(Degrees.of(0.0), Degrees.of(-15.0), Degrees.of(0.0))),
          1.0,
          SimConfig.LIMELIGHT_4);

  /** Active camera roster. Add, remove, or reorder cameras here. */
  public static final List<CameraConfig> CAMERAS =
      List.of(LEFT_LUMA, RIGHT_LUMA, CENTER_LUMA, FRONT_LIMELIGHT);

  // ---- Observation rejection thresholds ----

  /** Maximum allowed PnP pose ambiguity for unconstrained single-tag solves. */
  public static final double MAX_AMBIGUITY = 0.25;

  /** Maximum allowed height error from the floor plane (Z = 0) before rejecting a 3D pose. */
  public static final Distance MAX_Z_ERROR = Meters.of(0.5);

  /** Margin outside the field perimeter still accepted for robot poses near a wall. */
  public static final Distance FIELD_BORDER_MARGIN = Meters.of(0.25);

  /** Maximum range for unconstrained single-tag solves (beyond this, single-tag PnP gets noisy). */
  public static final Distance MAX_SINGLE_TAG_DISTANCE = Meters.of(4.5);

  /** Maximum average tag range accepted for any observation. */
  public static final Distance MAX_AVG_TAG_DISTANCE = Meters.of(7.0);

  /**
   * Maximum robot yaw rate at which gyro-constrained observations (MegaTag2 / PhotonVision trig)
   * are accepted. Rapid rotation magnifies small timestamp skew into lateral position error.
   */
  public static final AngularVelocity MAX_GYRO_CONSTRAINED_YAW_RATE = DegreesPerSecond.of(360.0);

  /** How long a camera holds its latest live target observation between frames before clearing. */
  public static final Time TARGET_HOLD_TIME = Milliseconds.of(120.0);

  // ---- Standard deviation scaling (tune via AdvantageKit Replay Watch) ----

  /** Linear (X/Y) standard deviation at 1 m with 1 tag, in meters. */
  public static final double LINEAR_STD_DEV_BASELINE = 0.02;

  /** Angular (theta) standard deviation at 1 m with 1 tag, in radians. */
  public static final double ANGULAR_STD_DEV_BASELINE = 0.06;

  /**
   * Extra trust multiplier applied to MegaTag2 X/Y observations (tighter than unconstrained PnP).
   */
  public static final double LINEAR_STD_DEV_MEGATAG2_FACTOR = 0.5;

  /** Extra trust multiplier applied to PhotonVision gyro-trig X/Y observations. */
  public static final double LINEAR_STD_DEV_TRIG_FACTOR = 0.65;

  /**
   * When false (recommended with a Pigeon 2), vision heading is ignored while enabled (theta std
   * dev = infinity) so the Kalman filter trusts the gyro exclusively during matches. Multi-tag
   * observations can still refine heading while disabled before a match starts.
   */
  public static final boolean FUSE_VISION_HEADING_WHILE_ENABLED = false;

  // ---- Limelight 4 hardware management ----

  /** Frames skipped per capture while disabled to prevent LL4 thermal throttling in queue/pits. */
  public static final int LL4_DISABLED_THROTTLE = 150;

  /** Full frame rate while enabled. */
  public static final int LL4_ENABLED_THROTTLE = 0;

  /** Complementary filter gain blending the LL4's 1 kHz internal IMU toward the Pigeon 2. */
  public static final double LL4_IMU_ASSIST_ALPHA = 0.001;

  // ---- Vision-assisted driving & alignment tuning ----

  /** Heading controller gains for aiming while driving (CTRE FieldCentricFacingAngle). */
  public static final double AIM_HEADING_KP = 6.0;

  public static final double AIM_HEADING_KI = 0.0;
  public static final double AIM_HEADING_KD = 0.25;

  /** Direct camera-tx visual servoing gains (rad/s per radian of tx error). */
  public static final double VISUAL_SERVO_KP = 5.0;

  public static final double VISUAL_SERVO_KD = 0.15;
  public static final Angle AIM_TOLERANCE = Degrees.of(2.0);

  /** Profiled translation controller for tag-relative lineups and standoff approaches. */
  public static final double ALIGN_TRANSLATION_KP = 3.5;

  public static final double ALIGN_TRANSLATION_KD = 0.1;
  public static final LinearVelocity ALIGN_MAX_VELOCITY = MetersPerSecond.of(3.0);
  public static final LinearAcceleration ALIGN_MAX_ACCELERATION = MetersPerSecondPerSecond.of(4.0);

  /** Profiled heading controller for tag-relative lineups. */
  public static final double ALIGN_HEADING_KP = 5.0;

  public static final double ALIGN_HEADING_KD = 0.15;
  public static final AngularVelocity ALIGN_MAX_ANGULAR_VELOCITY = RadiansPerSecond.of(6.0);
  public static final AngularAcceleration ALIGN_MAX_ANGULAR_ACCELERATION =
      RadiansPerSecondPerSecond.of(10.0);

  public static final Distance ALIGN_TRANSLATION_TOLERANCE = Centimeters.of(2.5);
  public static final Angle ALIGN_HEADING_TOLERANCE = Degrees.of(2.0);
  public static final Time ALIGN_SETTLE_TIME = Milliseconds.of(100.0);

  // ---- Pick-and-place tag-relative offset presets (2025 Reefscape examples) ----

  /**
   * Desired robot pose relative to an AprilTag's frame (+X out of the tag face, +Y to the tag's
   * left when looking out from the tag).
   *
   * <p>Example: a robot with 34 in bumpers scoring straight into a Reefscape reef branch uses
   * {@code standoffFromTag = Inches.of(19.0)} (half bumper + 2 in clearance) and {@code
   * lateralOffset = Inches.of(±6.47)} (half branch spacing).
   *
   * @param standoffFromTag distance straight out from the tag face along tag +X
   * @param lateralOffset lateral shift parallel to the tag face along tag +Y (+ = tag left, which
   *     is driver/robot right when facing the tag)
   * @param headingOffset robot heading relative to facing directly into the tag ({@code ZERO} =
   *     front bumper faces tag; {@code PI} = back bumper faces tag)
   */
  public record TagOffset(
      Distance standoffFromTag, Distance lateralOffset, Rotation2d headingOffset) {}

  /** 2025 Reefscape: left coral branch relative to facing the reef tag (6.47 in to robot left). */
  public static final TagOffset REEF_LEFT_BRANCH =
      new TagOffset(Inches.of(19.0), Inches.of(-6.47), Rotation2d.ZERO);

  /**
   * 2025 Reefscape: right coral branch relative to facing the reef tag (6.47 in to robot right).
   */
  public static final TagOffset REEF_RIGHT_BRANCH =
      new TagOffset(Inches.of(19.0), Inches.of(6.47), Rotation2d.ZERO);

  /** 2025 Reefscape: centered on a reef face for algae removal. */
  public static final TagOffset REEF_CENTER_ALGAE =
      new TagOffset(Inches.of(20.0), Inches.of(0.0), Rotation2d.ZERO);

  /** 2025 Reefscape: backed up flush to the coral station (rear intake facing the station tag). */
  public static final TagOffset CORAL_STATION =
      new TagOffset(Inches.of(19.5), Inches.of(0.0), Rotation2d.PI);

  /** Default standoff distance for the "get within distance of tag" example command. */
  public static final Distance DEFAULT_TAG_STANDOFF = Meters.of(2.0);
}
