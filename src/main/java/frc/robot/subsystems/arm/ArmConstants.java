package frc.robot.subsystems.arm;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Single-jointed arm constants, sized for a 2024 Crescendo shooter pivot.
 *
 * <p>Angles are from horizontal (0 = level, positive = up). The CANcoder sits on the arm pivot
 * (1:1) and is fused into the Kraken, so the arm knows its angle at boot.
 *
 * <p>PLACEHOLDER VALUES: tune on the real robot.
 */
public final class ArmConstants {
  private ArmConstants() {}

  // Hardware
  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final int MOTOR_ID = 15;
  public static final int CANCODER_ID = 16;
  public static final boolean MOTOR_INVERTED = false;
  public static final boolean CANCODER_CLOCKWISE_POSITIVE = false;

  /** Set so the CANcoder reads 0 with the arm level. */
  public static final Angle CANCODER_OFFSET = Rotations.of(0.0);

  // Geometry
  /** Motor rotations per arm rotation. */
  public static final double GEAR_RATIO = 60.0;

  public static final Angle MIN_ANGLE = Degrees.of(-10.0);
  public static final Angle MAX_ANGLE = Degrees.of(115.0);

  // Current limits
  public static final Current STATOR_LIMIT = Amps.of(60.0);
  public static final Current SUPPLY_LIMIT = Amps.of(40.0);

  // Slot 0 gains (position unit: arm rotations)
  public static final double KS = 0.15; // volts
  public static final double KG = 0.40; // volts at horizontal
  public static final double KV = 7.0; // volts per (rot/s)
  public static final double KA = 0.10; // volts per (rot/s^2)
  public static final double KP = 60.0; // volts per rot
  public static final double KD = 2.0; // volts per (rot/s)

  // Motion Magic
  public static final AngularVelocity CRUISE_VELOCITY = RotationsPerSecond.of(1.0);
  public static final AngularAcceleration ACCELERATION = RotationsPerSecondPerSecond.of(3.0);

  // State machine
  public static final Angle TOLERANCE = Degrees.of(1.0);
  public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.1);
  public static final Angle SETPOINT_DEADBAND = Degrees.of(0.1);
  public static final Time MOVE_TIMEOUT = Seconds.of(2.0);
  public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(2.0);
  public static final Current JAM_CURRENT = Amps.of(50.0);
  public static final Time JAM_DEBOUNCE = Seconds.of(0.5);

  // Status signal rates
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  // SysId
  public static final SysIdRoutine.Config SYSID_CONFIG =
      new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3.0), Seconds.of(10.0));
  public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(10.0);

  // Simulation
  public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
  public static final Distance ARM_LENGTH = Inches.of(20.0);
  public static final MomentOfInertia ARM_MOI = KilogramSquareMeters.of(0.5);
  public static final Angle SIM_STARTING_ANGLE = MIN_ANGLE;
}
