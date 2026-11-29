package frc.robot.subsystems.doublearm;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Double-jointed arm constants, sized for a 2023 Charged Up scoring arm.
 *
 * <p>Shoulder angle is from horizontal. Elbow angle is relative to the first link (0 = straight).
 * Both joints have a CANcoder on the joint (1:1) fused into the Kraken.
 *
 * <p>PLACEHOLDER VALUES: measure masses/lengths from CAD and tune gains on the robot.
 */
public final class DoubleArmConstants {
  private DoubleArmConstants() {}

  // Hardware
  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final int SHOULDER_ID = 20;
  public static final int SHOULDER_CANCODER_ID = 21;
  public static final int ELBOW_ID = 19;
  public static final int ELBOW_CANCODER_ID = 23;
  public static final boolean SHOULDER_INVERTED = false;
  public static final boolean ELBOW_INVERTED = false;
  public static final boolean SHOULDER_CANCODER_CLOCKWISE_POSITIVE = false;
  public static final boolean ELBOW_CANCODER_CLOCKWISE_POSITIVE = false;

  /** Set so the shoulder CANcoder reads 0 with the first link level. */
  public static final Angle SHOULDER_CANCODER_OFFSET = Rotations.of(0.0);

  /** Set so the elbow CANcoder reads 0 with the second link in line with the first. */
  public static final Angle ELBOW_CANCODER_OFFSET = Rotations.of(0.0);

  // Gearing (motor rotations per joint rotation)
  public static final double SHOULDER_GEAR_RATIO = 100.0;
  public static final double ELBOW_GEAR_RATIO = 60.0;

  // Range of motion (elbow ±170° sits 10° from CANcoder's default ±180° discontinuity — do not
  // rest the elbow past ±180° at boot without shifting AbsoluteSensorDiscontinuityPoint).
  public static final Angle SHOULDER_MIN = Degrees.of(-90.0);
  public static final Angle SHOULDER_MAX = Degrees.of(90.0);
  public static final Angle ELBOW_MIN = Degrees.of(-170.0);
  public static final Angle ELBOW_MAX = Degrees.of(170.0);

  // Link properties
  public static final Distance SHOULDER_LENGTH = Inches.of(30.0);
  public static final Distance ELBOW_LENGTH = Inches.of(25.0);

  /** Distance from each joint to its link's center of mass. */
  public static final Distance SHOULDER_COM = Inches.of(15.0);

  public static final Distance ELBOW_COM = Inches.of(14.0);
  public static final Mass SHOULDER_MASS = Pounds.of(8.0);

  /** Second link plus end effector. */
  public static final Mass ELBOW_MASS = Pounds.of(7.0);

  /** Moments of inertia about each link's center of mass. */
  public static final MomentOfInertia SHOULDER_MOI = KilogramSquareMeters.of(0.25);

  public static final MomentOfInertia ELBOW_MOI = KilogramSquareMeters.of(0.15);
  public static final DCMotor SHOULDER_MOTOR = DCMotor.getKrakenX60Foc(1);
  public static final DCMotor ELBOW_MOTOR = DCMotor.getKrakenX60Foc(1);

  /**
   * Which inverse-kinematics solution Cartesian goals use. Flip if the elbow bends the wrong way.
   */
  public static final boolean ELBOW_UP = true;

  // Current limits
  public static final Current STATOR_LIMIT = Amps.of(60.0);
  public static final Current SUPPLY_LIMIT = Amps.of(40.0);

  // Slot 0 gains (position unit: joint rotations). No kG; gravity comes from DoubleArmDynamics.
  public static final double SHOULDER_KS = 0.15;
  public static final double SHOULDER_KV = 11.0;
  public static final double SHOULDER_KA = 0.2;
  public static final double SHOULDER_KP = 80.0;
  public static final double SHOULDER_KD = 3.0;
  public static final double ELBOW_KS = 0.12;
  public static final double ELBOW_KV = 7.0;
  public static final double ELBOW_KA = 0.1;
  public static final double ELBOW_KP = 60.0;
  public static final double ELBOW_KD = 2.0;

  // Motion Magic
  public static final AngularVelocity SHOULDER_CRUISE_VELOCITY = RotationsPerSecond.of(0.6);
  public static final AngularAcceleration SHOULDER_ACCELERATION =
      RotationsPerSecondPerSecond.of(2.0);
  public static final AngularVelocity ELBOW_CRUISE_VELOCITY = RotationsPerSecond.of(1.0);
  public static final AngularAcceleration ELBOW_ACCELERATION = RotationsPerSecondPerSecond.of(3.0);

  // State machine
  public static final Angle TOLERANCE = Degrees.of(1.5);
  public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.1);

  public static final Time MOVE_TIMEOUT = Seconds.of(3.0);
  public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(2.0);
  public static final Current JAM_CURRENT = Amps.of(50.0);
  public static final Time JAM_DEBOUNCE = Seconds.of(0.5);

  // Status signal rates
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  // SysId (one joint at a time; the other holds position)
  public static final SysIdRoutine.Config SYSID_CONFIG =
      new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3.0), Seconds.of(10.0));
  public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(10.0);

  // Simulation (matches STOW: folded upright on the same elbow-up branch as Cartesian goals)
  public static final Angle SIM_STARTING_SHOULDER = Degrees.of(85.0);
  public static final Angle SIM_STARTING_ELBOW = Degrees.of(-155.0);
}
