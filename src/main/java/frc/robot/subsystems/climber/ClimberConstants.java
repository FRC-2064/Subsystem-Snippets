package frc.robot.subsystems.climber;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Climber constants (winch/telescoping cage climber with dual gain slots and optional servo
 * ratchet).
 *
 * <p>PLACEHOLDER VALUES: every ID, ratio, gain, limit, and PWM pulse width must be measured or
 * tuned on the real robot.
 */
public final class ClimberConstants {
  private ClimberConstants() {}

  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final int LEADER_ID = 55;
  public static final int FOLLOWER_ID = 56;
  public static final boolean LEADER_INVERTED = false;
  public static final boolean FOLLOWER_OPPOSED = true;

  /** Optional mechanical ratchet servo on a SystemCore PWM port (locks climb after disable). */
  public static final boolean HAS_RATCHET_SERVO = true;

  public static final int RATCHET_PWM_CHANNEL = 0;

  /** Standard hobby servo pulse widths (microseconds) for engaged vs disengaged ratchet. */
  public static final int RATCHET_ENGAGED_US = 1000;

  public static final int RATCHET_DISENGAGED_US = 2000;

  /** Wait time after disengaging the ratchet before driving upward so the pawl clears cleanly. */
  public static final Time RATCHET_RELEASE_TIME = Milliseconds.of(150.0);

  /** Gearbox ratio (motor rotations per drum rotation) and cable/stage travel per drum rotation. */
  public static final double GEAR_RATIO = 25.0;

  public static final Distance DRUM_RADIUS = Inches.of(0.75);
  public static final Distance DISTANCE_PER_ROTATION = DRUM_RADIUS.times(2.0 * Math.PI);

  public static final Distance MIN_EXTENSION = Inches.of(0.0);
  public static final Distance MAX_EXTENSION = Inches.of(24.0);
  public static final Distance DEPLOY_EXTENSION = Inches.of(22.0);
  public static final Distance CLIMB_EXTENSION = Inches.of(2.0);

  public static final Current STATOR_LIMIT = Amps.of(100.0);
  public static final Current SUPPLY_LIMIT = Amps.of(60.0);

  // Slot 0: unloaded deploy / stow
  public static final double UNLOADED_KS = 0.25;
  public static final double UNLOADED_KV = 4.0;
  public static final double UNLOADED_KA = 0.1;
  public static final double UNLOADED_KP = 35.0;
  public static final double UNLOADED_KD = 0.5;

  // Slot 1: climbing under full robot weight
  public static final double CLIMB_KS = 0.4;
  public static final double CLIMB_KV = 5.0;
  public static final double CLIMB_KA = 0.2;
  public static final double CLIMB_KP = 55.0;
  public static final double CLIMB_KD = 1.0;

  public static final LinearVelocity CRUISE_VELOCITY = MetersPerSecond.of(0.6);
  public static final LinearAcceleration ACCELERATION = MetersPerSecondPerSecond.of(2.5);

  public static final Distance POSITION_TOLERANCE = Inches.of(0.5);
  public static final Time AT_GOAL_DEBOUNCE = Milliseconds.of(100.0);

  /** Current-based homing to the retracted hardstop. */
  public static final Voltage HOMING_VOLTAGE = Volts.of(-2.0);

  public static final Current HOMING_CURRENT = Amps.of(30.0);
  public static final Time HOMING_DEBOUNCE = Milliseconds.of(150.0);
  public static final Time HOMING_TIMEOUT = Seconds.of(4.0);

  /** Jam detection while moving unloaded or climbing. */
  public static final LinearVelocity STALL_SPEED = InchesPerSecond.of(0.5);

  public static final Current JAM_CURRENT = Amps.of(90.0);

  public static final Time JAM_DEBOUNCE = Milliseconds.of(500.0);
  public static final Time MOVE_TIMEOUT = Seconds.of(6.0);

  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  public static final Distance SYSID_LIMIT_MARGIN = Inches.of(2.0);
  public static final SysIdRoutine.Config SYSID_CONFIG =
      new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3.0), Seconds.of(6.0));

  public static final DCMotor SIM_MOTORS = DCMotor.getKrakenX60Foc(2);
  public static final Mass SIM_UNLOADED_MASS = Pounds.of(6.0);
  public static final Mass SIM_ROBOT_MASS = Pounds.of(125.0);
}
