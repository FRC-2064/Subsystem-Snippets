package frc.robot.auto;

import static org.wpilib.units.Units.*;

import org.wpilib.units.measure.*;

/**
 * Choreo trajectory-following constants for CTRE swerve.
 *
 * <p>PLACEHOLDER VALUES: tune X/Y and heading gains on the real robot using AdvantageScope ({@code
 * Auto/TargetPose} vs {@code Drive/Pose}).
 */
public final class AutoConstants {
  private AutoConstants() {}

  /** Translation (X and Y) feedback gains on top of Choreo velocity + force feedforwards. */
  public static final double TRANSLATION_KP = 5.0;

  public static final double TRANSLATION_KI = 0.0;
  public static final double TRANSLATION_KD = 0.0;

  /** Heading feedback gains on top of Choreo omega feedforward. */
  public static final double HEADING_KP = 5.0;

  public static final double HEADING_KI = 0.0;
  public static final double HEADING_KD = 0.0;

  /**
   * When true, applies Choreo's per-module X/Y wheel force feedforwards to CTRE's {@code
   * ApplyFieldVelocity} request for sharper acceleration tracking.
   */
  public static final boolean USE_WHEEL_FORCE_FEEDFORWARDS = true;

  /** Final pose tolerances when settling at the end of a trajectory. */
  public static final Distance FINAL_TRANSLATION_TOLERANCE = Centimeters.of(4.0);

  public static final Angle FINAL_HEADING_TOLERANCE = Degrees.of(2.5);

  /** Maximum extra time spent holding the final pose after {@code totalTime} when stopping. */
  public static final Time SETTLE_TIMEOUT = Milliseconds.of(300.0);

  /** Example AprilTag ID used by the Choreo + Vision lineup autonomous example. */
  public static final int EXAMPLE_LINEUP_TAG_ID = 10;
}
