package frc.robot.turretshooter;

import static org.wpilib.units.Units.*;

import frc.robot.Constants;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.*;

/** Turret shooter constants (2026 REBUILT). PLACEHOLDER VALUES beyond the 2026 geometry. */
public final class TurretShooterConstants {
  private TurretShooterConstants() {}

  /** 2026 hub width. */
  public static final Distance HUB_WIDTH = Inches.of(47.0);

  /**
   * Blue hub center: AprilTag 26 (on the hub's near face) plus half the hub width, at the field's
   * center line, as in 2064's 2026 FieldConstants. Flip with {@code AllianceFlip} for red.
   */
  public static final Translation2d BLUE_HUB =
      new Translation2d(
          Constants.FIELD.getTagPose(26).orElseThrow().getX() + HUB_WIDTH.in(Meters) / 2.0,
          Constants.FIELD.getFieldWidth() / 2.0);

  /** Turret axis relative to robot center (2026 ROBOT_CENTER_TO_SHOOTER translation). */
  public static final Translation2d TURRET_OFFSET =
      new Translation2d(Inches.of(-5.375), Inches.of(-1.25));

  /** Height of the turret pivot above the floor, for 3D stick visualization in AdvantageScope. */
  public static final Distance TURRET_HEIGHT = Inches.of(18.0);

  /** Length of the 3D aim stick rendered on top of the drive base in AdvantageScope. */
  public static final Distance AIM_STICK_LENGTH = Meters.of(0.8);

  /**
   * Direction of turret angle zero relative to robot forward. The Phase 1 turret uses 0 = robot
   * forward; 2064's 2026 turret was mounted with zero facing robot left (90 degrees).
   */
  public static final Rotation2d TURRET_ZERO = Rotation2d.ZERO;

  /** Pose latency compensation (2026 value). */
  public static final Time LATENCY = Seconds.of(0.06);

  /** Shoot-on-the-move: virtual target iterations and convergence. */
  public static final int ITERATIONS = 10;

  public static final Distance CONVERGENCE_TOLERANCE = Centimeters.of(1.0);

  /** Below this turret speed the lead is skipped (2026 value). */
  public static final LinearVelocity MIN_LEAD_SPEED = MetersPerSecond.of(0.05);

  /**
   * Turret error allowed for a shot. Looser than the turret's own goal tolerance because a moving
   * target is tracked continuously: 2 degrees is about 12 cm at 3.5 m, and the hub opening is 47
   * in.
   */
  public static final Angle AIM_TOLERANCE = Degrees.of(2.0);
}
