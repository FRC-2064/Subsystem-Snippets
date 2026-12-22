package frc.robot.subsystems.visionSubsystem;

import static org.wpilib.units.Units.*;

import java.util.List;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.*;

/**
 * Camera roster, pose filtering thresholds, standard deviation scaling, and lineup gains. Measure
 * your own camera mounts in robot space (+X forward, +Y left, +Z up) before running on a robot.
 */
public final class VisionConstants {
    // TYPES

    /** Hardware driver to use for a camera on the real robot. */
    public enum CameraType {
        /** Limelight 4 running Limelight OS 2027+ (LimelightLib 2). */
        LIMELIGHT_4,
        /** Luma P1/P2 (or any coprocessor) running PhotonVision. */
        PHOTONVISION
    }

    /** Lens resolution, FOV, noise, and latency settings used by PhotonVision simulation. */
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
     * Settings for one camera mounted on the robot. {@code stdDevFactor} scales how much we trust
     * this camera (1.0 is baseline; higher trusts it less).
     */
    public record CameraConfig(
            String name,
            CameraType type,
            Transform3d robotToCamera,
            double stdDevFactor,
            SimConfig sim) {}

    /**
     * Desired robot pose relative to an AprilTag (+X straight out of the tag face, +Y to the tag's
     * left). {@code headingOffset} is relative to facing into the tag (ZERO = front bumper faces
     * tag, PI = back bumper faces tag).
     */
    public record TagOffset(
            Distance standoffFromTag, Distance lateralOffset, Rotation2d headingOffset) {}

    // CAMERAS

    /** Example roster: three rear/corner Luma cameras and one front Limelight 4. */
    public static final class Cameras {
        public static final CameraConfig LEFT_LUMA =
                new CameraConfig(
                        "luma-left",
                        CameraType.PHOTONVISION,
                        new Transform3d(
                                new Translation3d(
                                        Inches.of(-11.62), Inches.of(11.81), Inches.of(7.84)),
                                new Rotation3d(
                                        Degrees.of(0.0), Degrees.of(-15.0), Degrees.of(135.0))),
                        1.0,
                        SimConfig.LUMA_OV9281);

        public static final CameraConfig RIGHT_LUMA =
                new CameraConfig(
                        "luma-right",
                        CameraType.PHOTONVISION,
                        new Transform3d(
                                new Translation3d(
                                        Inches.of(-11.62), Inches.of(-11.81), Inches.of(7.84)),
                                new Rotation3d(
                                        Degrees.of(0.0), Degrees.of(-15.0), Degrees.of(225.0))),
                        1.0,
                        SimConfig.LUMA_OV9281);

        public static final CameraConfig CENTER_LUMA =
                new CameraConfig(
                        "luma-center",
                        CameraType.PHOTONVISION,
                        new Transform3d(
                                new Translation3d(
                                        Inches.of(-12.56), Inches.of(1.45), Inches.of(11.34)),
                                new Rotation3d(
                                        Degrees.of(0.0), Degrees.of(-10.0), Degrees.of(180.0))),
                        1.1,
                        SimConfig.LUMA_OV9281);

        public static final CameraConfig FRONT_LIMELIGHT =
                new CameraConfig(
                        "limelight-front",
                        CameraType.LIMELIGHT_4,
                        new Transform3d(
                                new Translation3d(
                                        Inches.of(11.50), Inches.of(0.0), Inches.of(9.50)),
                                new Rotation3d(
                                        Degrees.of(0.0), Degrees.of(-15.0), Degrees.of(0.0))),
                        1.0,
                        SimConfig.LIMELIGHT_4);

        /** Active camera roster. Add, remove, or reorder cameras here. */
        public static final List<CameraConfig> CAMERAS =
                List.of(LEFT_LUMA, RIGHT_LUMA, CENTER_LUMA, FRONT_LIMELIGHT);
    }

    // FILTERING

    /** Thresholds for throwing out noisy or physically impossible pose solves. */
    public static final class Filtering {
        // Max PnP ambiguity for unconstrained single-tag solves (0 to 1).
        public static final double MAX_AMBIGUITY = 0.25;

        // Reject 3D poses that think the robot is floating or underground.
        public static final Distance MAX_Z_ERROR = Inches.of(20);

        // Allow a small margin outside the field border when pressed against a wall.
        public static final Distance FIELD_BORDER_MARGIN = Inches.of(10);

        // Single-tag PnP gets noisy past ~15 ft; multi-tag holds up further out.
        public static final Distance MAX_SINGLE_TAG_DISTANCE = Feet.of(15);
        public static final Distance MAX_AVG_TAG_DISTANCE = Feet.of(23);

        // Spinning fast turns tiny timestamp errors into sideways pose jumps on MT2/trig.
        public static final AngularVelocity MAX_GYRO_CONSTRAINED_YAW_RATE =
                DegreesPerSecond.of(360.0);

        // Hold the latest live target briefly between camera frames so aiming doesn't flicker.
        public static final Time TARGET_HOLD_TIME = Milliseconds.of(120.0);
    }

    // STANDARD DEVIATIONS

    /**
     * Baseline pose uncertainty at 1 meter with 1 tag (in meters and radians for the pose
     * estimator). Tune these in AdvantageKit Replay Watch if vision feels too twitchy or too slow.
     */
    public static final class StdDevs {
        public static final double LINEAR_STD_DEV_BASELINE = 0.02;
        public static final double ANGULAR_STD_DEV_BASELINE = 0.06;

        // Gyro-constrained solves are tighter in X/Y than unconstrained PnP.
        public static final double LINEAR_STD_DEV_MEGATAG2_FACTOR = 0.5;
        public static final double LINEAR_STD_DEV_TRIG_FACTOR = 0.65;

        // Leave false with a Pigeon 2 so we trust the gyro during matches and only let multi-tag
        // vision refine heading while disabled.
        public static final boolean FUSE_VISION_HEADING_WHILE_ENABLED = false;
    }

    // LIMELIGHT

    /** Thermal and IMU settings for Limelight 4 cameras. */
    public static final class Limelight {
        // Skip frames while disabled so the LL4 stays cool in the pits and queue.
        public static final int DISABLED_THROTTLE = 150;
        public static final int ENABLED_THROTTLE = 0;

        // Gently pull the LL4's 1 kHz internal IMU toward the Pigeon 2 heading.
        public static final double IMU_ASSIST_ALPHA = 0.001;
    }

    // AIMING AND ALIGNMENT

    /** Heading gains for aim-while-driving and live camera tx servoing (rad/s per rad). */
    public static final class Aiming {
        public static final double AIM_HEADING_P = 6.0;
        public static final double AIM_HEADING_I = 0.0;
        public static final double AIM_HEADING_D = 0.25;

        public static final double VISUAL_SERVO_P = 5.0;
        public static final double VISUAL_SERVO_D = 0.15;
        public static final Angle AIM_TOLERANCE = Degrees.of(2.0);
    }

    /**
     * Profiled pose controller settings for tag lineups. PID gains operate in WPILib SI units
     * (meters, radians, and seconds) since Pose2d and ChassisVelocities are in SI.
     */
    public static final class Alignment {
        public static final double ALIGN_TRANSLATION_P = 3.5;
        public static final double ALIGN_TRANSLATION_D = 0.1;
        public static final LinearVelocity ALIGN_MAX_VELOCITY = FeetPerSecond.of(10.0);
        public static final LinearAcceleration ALIGN_MAX_ACCELERATION =
                FeetPerSecondPerSecond.of(13.0);

        public static final double ALIGN_HEADING_P = 5.0;
        public static final double ALIGN_HEADING_D = 0.15;
        public static final AngularVelocity ALIGN_MAX_ANGULAR_VELOCITY = RadiansPerSecond.of(6.0);
        public static final AngularAcceleration ALIGN_MAX_ANGULAR_ACCELERATION =
                RadiansPerSecondPerSecond.of(10.0);

        public static final Distance ALIGN_TRANSLATION_TOLERANCE = Inches.of(1.0);
        public static final Angle ALIGN_HEADING_TOLERANCE = Degrees.of(2.0);
        // Use 20% of the new position on each pass. Smaller values smooth out more noise but add
        // delay.
        public static final double POSITION_WEIGHT = 0.2;
        public static final Time ALIGN_SETTLE_TIME = Milliseconds.of(100.0);
    }

    // OFFSETS

    /** Example tag-relative scoring and pickup offsets (2025 REEFSCAPE geometry). */
    public static final class Offsets {
        // 34 in bumpers + 2 in clearance = 19 in standoff; branches are 6.47 in from tag center.
        public static final TagOffset REEF_LEFT_BRANCH =
                new TagOffset(Inches.of(19.0), Inches.of(-6.47), Rotation2d.ZERO);
        public static final TagOffset REEF_RIGHT_BRANCH =
                new TagOffset(Inches.of(19.0), Inches.of(6.47), Rotation2d.ZERO);
        public static final TagOffset REEF_CENTER_ALGAE =
                new TagOffset(Inches.of(20.0), Inches.of(0.0), Rotation2d.ZERO);

        // Backed up flush to the coral station with the rear intake facing the tag.
        public static final TagOffset CORAL_STATION =
                new TagOffset(Inches.of(19.5), Inches.of(0.0), Rotation2d.PI);

        // Default standoff distance for the approach-tag-to-distance demo command.
        public static final Distance DEFAULT_TAG_STANDOFF = Feet.of(6.5);
    }
}
