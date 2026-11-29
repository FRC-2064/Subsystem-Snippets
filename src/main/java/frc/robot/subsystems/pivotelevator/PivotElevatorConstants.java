package frc.robot.subsystems.pivotelevator;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Pivoting elevator constants, sized for a 2025 Reefscape pivot + telescope + wrist (2910 2025
 * style). Pivot angle is from horizontal; extension is beyond fully retracted; wrist angle is
 * relative to the telescope. PLACEHOLDER VALUES: measure masses from CAD and tune on the robot.
 */
public final class PivotElevatorConstants {
  private PivotElevatorConstants() {}

  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  // ---------------------------------------------------------------- hardware
  public static final int PIVOT_LEADER_ID = 45;
  public static final int PIVOT_FOLLOWER_ID = 46;
  public static final int PIVOT_CANCODER_ID = 47;
  public static final int TELESCOPE_LEADER_ID = 48;
  public static final int TELESCOPE_FOLLOWER_ID = 49;
  public static final int WRIST_ID = 50;
  public static final int WRIST_CANCODER_ID = 51;

  public static final boolean PIVOT_INVERTED = false;
  public static final boolean PIVOT_FOLLOWER_OPPOSED = true;
  public static final boolean PIVOT_CANCODER_CLOCKWISE_POSITIVE = false;

  /** Set so the pivot CANcoder reads 0 with the telescope level. */
  public static final Angle PIVOT_CANCODER_OFFSET = Rotations.of(0.0);

  public static final boolean TELESCOPE_INVERTED = false;
  public static final boolean TELESCOPE_FOLLOWER_OPPOSED = true;

  public static final boolean WRIST_INVERTED = false;
  public static final boolean WRIST_CANCODER_CLOCKWISE_POSITIVE = false;

  /** Set so the wrist CANcoder reads 0 with the end effector in line with the telescope. */
  public static final Angle WRIST_CANCODER_OFFSET = Rotations.of(0.0);

  // ---------------------------------------------------------------- gearing
  /** Motor rotations per pivot rotation. */
  public static final double PIVOT_GEAR_RATIO = 120.0;

  /** Motor rotations per telescope drum rotation. */
  public static final double TELESCOPE_GEAR_RATIO = 5.0;

  public static final Distance TELESCOPE_DRUM_RADIUS = Inches.of(0.75);

  /** Extension per drum rotation (multiply by stage count for cascade rigging). */
  public static final Distance TELESCOPE_DISTANCE_PER_ROTATION =
      Meters.of(2.0 * Math.PI * TELESCOPE_DRUM_RADIUS.in(Meters));

  /** Motor rotations per wrist rotation. */
  public static final double WRIST_GEAR_RATIO = 40.0;

  // ---------------------------------------------------------------- range and geometry
  public static final Angle PIVOT_MIN = Degrees.of(-5.0);
  public static final Angle PIVOT_MAX = Degrees.of(100.0);
  public static final Distance MAX_EXTENSION = Inches.of(50.0);
  public static final Angle WRIST_MIN = Degrees.of(-120.0);
  public static final Angle WRIST_MAX = Degrees.of(120.0);

  /** Pivot axis to wrist axis with the telescope fully retracted. */
  public static final Distance RETRACTED_LENGTH = Inches.of(30.0);

  /** Highest the wrist axis may go above the pivot axis (height limit). */
  public static final Distance MAX_HEIGHT = Inches.of(80.0);

  /** Farthest the wrist axis may go in front of or behind the pivot axis (extension limit). */
  public static final Distance MAX_REACH = Inches.of(46.0);

  // ---------------------------------------------------------------- safety sequencing
  /** Pivot moves larger than this retract the telescope first. */
  public static final Angle SWING_THRESHOLD = Degrees.of(25.0);

  /** Extension used while swinging. */
  public static final Distance SAFE_EXTENSION = Inches.of(2.0);

  /** Wrist angle used while swinging. */
  public static final Angle WRIST_TUCK = Degrees.of(0.0);

  // ---------------------------------------------------------------- masses (for feedforward/sim)
  /** Fixed outer stage that only rotates with the pivot. */
  public static final Mass BASE_MASS = Pounds.of(6.0);

  public static final Distance BASE_COM = Inches.of(15.0);

  /** Fixed outer stage moment of inertia about the pivot axis. */
  public static final MomentOfInertia BASE_MOI = KilogramSquareMeters.of(0.4);

  /** Moving telescope stage; its CoM moves out with the extension. */
  public static final Mass CARRIAGE_MASS = Pounds.of(5.0);

  public static final Distance CARRIAGE_COM = Inches.of(20.0);

  /** Wrist plus end effector. */
  public static final Mass WRIST_MASS = Pounds.of(8.0);

  /** Wrist axis to wrist + end effector CoM. */
  public static final Distance WRIST_COM = Inches.of(6.0);

  /** Wrist plus end effector moment of inertia about its own center of mass. */
  public static final MomentOfInertia WRIST_MOI = KilogramSquareMeters.of(0.05);

  /**
   * Rotor inertia per motor, for simulation. Not published by WCP; estimated from rotor size (about
   * 0.2 kg at 2 cm radius for the X60, half that for the X44).
   */
  public static final MomentOfInertia KRAKEN_X60_ROTOR_MOI = KilogramSquareMeters.of(4.0e-5);

  public static final MomentOfInertia KRAKEN_X44_ROTOR_MOI = KilogramSquareMeters.of(2.0e-5);
  public static final DCMotor PIVOT_MOTORS = DCMotor.getKrakenX60Foc(2);
  public static final DCMotor TELESCOPE_MOTORS = DCMotor.getKrakenX60Foc(2);
  public static final DCMotor WRIST_MOTOR = DCMotor.getKrakenX44Foc(1);

  // ---------------------------------------------------------------- current limits
  public static final Current PIVOT_STATOR_LIMIT = Amps.of(80.0);
  public static final Current TELESCOPE_STATOR_LIMIT = Amps.of(80.0);
  public static final Current WRIST_STATOR_LIMIT = Amps.of(40.0);
  public static final Current SUPPLY_LIMIT = Amps.of(50.0);

  // ---------------------------------------------------------------- gains (no kG; see dynamics)
  public static final double PIVOT_KS = 0.20; // volts
  public static final double PIVOT_KV = 14.0; // volts per (rot/s)
  public static final double PIVOT_KA = 0.30;
  public static final double PIVOT_KP = 90.0;
  public static final double PIVOT_KD = 4.0;
  public static final double TELESCOPE_KS = 0.15; // volts
  public static final double TELESCOPE_KV = 5.0; // volts per (m/s)
  public static final double TELESCOPE_KA = 0.10;
  public static final double TELESCOPE_KP = 40.0;
  public static final double TELESCOPE_KD = 1.0;
  public static final double WRIST_KS = 0.10; // volts
  public static final double WRIST_KV = 3.8; // volts per (rot/s)
  public static final double WRIST_KA = 0.05;
  public static final double WRIST_KP = 60.0;
  public static final double WRIST_KD = 1.5;

  public static final AngularVelocity PIVOT_CRUISE_VELOCITY = RotationsPerSecond.of(0.4);
  public static final AngularAcceleration PIVOT_ACCELERATION = RotationsPerSecondPerSecond.of(1.2);
  public static final LinearVelocity TELESCOPE_CRUISE_VELOCITY = MetersPerSecond.of(2.0);
  public static final LinearAcceleration TELESCOPE_ACCELERATION = MetersPerSecondPerSecond.of(8.0);
  public static final AngularVelocity WRIST_CRUISE_VELOCITY = RotationsPerSecond.of(1.5);
  public static final AngularAcceleration WRIST_ACCELERATION = RotationsPerSecondPerSecond.of(5.0);

  // ---------------------------------------------------------------- state machine
  public static final Angle PIVOT_TOLERANCE = Degrees.of(1.5);
  public static final Distance TELESCOPE_TOLERANCE = Inches.of(0.5);
  public static final Angle WRIST_TOLERANCE = Degrees.of(2.0);
  public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.1);

  /** Longest a single motion sub-state may take before declaring a jam. */
  public static final Time MOVE_TIMEOUT = Seconds.of(3.0);

  public static final AngularVelocity PIVOT_STALL_VELOCITY = DegreesPerSecond.of(2.0);
  public static final LinearVelocity TELESCOPE_STALL_VELOCITY = InchesPerSecond.of(0.5);
  public static final AngularVelocity WRIST_STALL_VELOCITY = DegreesPerSecond.of(3.0);
  public static final Current PIVOT_JAM_CURRENT = Amps.of(70.0);
  public static final Current TELESCOPE_JAM_CURRENT = Amps.of(70.0);
  public static final Current WRIST_JAM_CURRENT = Amps.of(35.0);
  public static final Time JAM_DEBOUNCE = Seconds.of(0.5);

  // Telescope homing (retract into the hardstop until it stalls)
  public static final Voltage HOMING_VOLTAGE = Volts.of(-1.5);
  public static final Current HOMING_CURRENT = Amps.of(25.0);
  public static final Time HOMING_DEBOUNCE = Seconds.of(0.25);
  public static final Time HOMING_TIMEOUT = Seconds.of(4.0);

  // ---------------------------------------------------------------- SysId
  public static final SysIdRoutine.Config PIVOT_SYSID =
      new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3.0), Seconds.of(10.0));
  public static final SysIdRoutine.Config TELESCOPE_SYSID =
      new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(4.0), Seconds.of(8.0));
  public static final SysIdRoutine.Config WRIST_SYSID =
      new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(2.0), Seconds.of(8.0));
  public static final Angle PIVOT_SYSID_MARGIN = Degrees.of(10.0);
  public static final Distance TELESCOPE_SYSID_MARGIN = Inches.of(4.0);
  public static final Angle WRIST_SYSID_MARGIN = Degrees.of(15.0);

  // ---------------------------------------------------------------- simulation
  public static final Angle SIM_STARTING_PIVOT = Degrees.of(85.0);
  public static final Angle SIM_STARTING_WRIST = Degrees.of(0.0);
}
