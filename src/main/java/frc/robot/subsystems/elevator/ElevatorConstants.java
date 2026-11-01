package frc.robot.subsystems.elevator;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Elevator constants, sized for a 2025 Reefscape two-motor elevator.
 *
 * <p>PLACEHOLDER VALUES: every ID, ratio, gain, and limit here must be measured or tuned on the
 * real robot (gains from SysId).
 */
public final class ElevatorConstants {
  private ElevatorConstants() {}

  // Hardware
  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final int LEADER_ID = 10;
  public static final int FOLLOWER_ID = 11;
  public static final boolean LEADER_INVERTED = false;

  /** Whether the follower spins opposite the leader. */
  public static final boolean FOLLOWER_OPPOSED = true;

  // Geometry
  /** Motor rotations per drum rotation. */
  public static final double GEAR_RATIO = 5.0;

  public static final Distance DRUM_RADIUS = Inches.of(0.875);

  /** Carriage travel per carriage-stage rigging ratio (2 for a cascade second stage, etc.). */
  public static final double RIGGING_RATIO = 1.0;

  /** Carriage travel per drum rotation. */
  public static final Distance DISTANCE_PER_ROTATION =
      Meters.of(2.0 * Math.PI * DRUM_RADIUS.in(Meters) * RIGGING_RATIO);

  public static final Distance MIN_HEIGHT = Inches.of(0.0);
  public static final Distance MAX_HEIGHT = Inches.of(72.0);

  // Current limits
  public static final Current STATOR_LIMIT = Amps.of(80.0);
  public static final Current SUPPLY_LIMIT = Amps.of(60.0);

  // Slot 0 gains. The Talon's position unit is meters of carriage travel (see ElevatorIOTalonFX).
  public static final double KS = 0.10; // volts
  public static final double KG = 0.35; // volts
  public static final double KV = 4.0; // volts per (m/s)
  public static final double KA = 0.10; // volts per (m/s^2)
  public static final double KP = 40.0; // volts per m
  public static final double KD = 1.0; // volts per (m/s)

  // Motion Magic
  public static final LinearVelocity CRUISE_VELOCITY = MetersPerSecond.of(2.5);
  public static final LinearAcceleration ACCELERATION = MetersPerSecondPerSecond.of(8.0);

  // State machine
  public static final Distance TOLERANCE = Inches.of(0.5);
  public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.1);

  /** A new setpoint is only sent once the target moves at least this far. */
  public static final Distance SETPOINT_DEADBAND = Inches.of(0.05);

  /** Longest a fixed-goal move may take before the elevator is declared jammed. */
  public static final Time MOVE_TIMEOUT = Seconds.of(3.0);

  /** Below this speed the carriage counts as stalled. */
  public static final LinearVelocity STALL_VELOCITY = InchesPerSecond.of(0.5);

  public static final Current JAM_CURRENT = Amps.of(70.0);
  public static final Time JAM_DEBOUNCE = Seconds.of(0.5);

  // Homing (drive down into the bottom hardstop until it stalls)
  public static final Voltage HOMING_VOLTAGE = Volts.of(-1.5);
  public static final Current HOMING_CURRENT = Amps.of(25.0);
  public static final Time HOMING_DEBOUNCE = Seconds.of(0.25);
  public static final Time HOMING_TIMEOUT = Seconds.of(4.0);

  // Status signal rates
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  // SysId
  public static final SysIdRoutine.Config SYSID_CONFIG =
      new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(4.0), Seconds.of(10.0));

  /** Tests stop this far from either end of travel. */
  public static final Distance SYSID_LIMIT_MARGIN = Inches.of(4.0);

  // Simulation
  public static final DCMotor SIM_MOTORS = DCMotor.getKrakenX60Foc(2);
  public static final Mass CARRIAGE_MASS = Pounds.of(15.0);
}
