package frc.robot.subsystems.turret;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.CrtSolver;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Turret constants from 2064's 2026 REBUILT robot (Kraken X44, 32:1, 13T/14T CANcoders on an 80T
 * drive gear). Angle 0 = facing robot forward, positive = counter-clockwise from above. PLACEHOLDER
 * VALUES beyond the 2026 numbers: tune on the robot.
 */
public final class TurretConstants {
  private TurretConstants() {}

  /** How the turret knows its absolute angle at boot. Each mode has its own travel limits. */
  public enum SensorMode {
    /** Two CANcoders on 13T and 14T gears meshed with the 80T drive gear, solved with CRT. */
    DUAL_CANCODER_CRT(Degrees.of(-10.0), Degrees.of(200.0)),
    /**
     * One CANcoder geared 1:1 with the turret, fused into the Kraken. It is only unique within one
     * rotation, so travel is kept to about 180 degrees.
     */
    SINGLE_CANCODER(Degrees.of(-90.0), Degrees.of(90.0));

    public final Angle min;
    public final Angle max;

    SensorMode(Angle min, Angle max) {
      this.min = min;
      this.max = max;
    }
  }

  public static final SensorMode SENSOR_MODE = SensorMode.DUAL_CANCODER_CRT;
  public static final Angle MIN_ANGLE = SENSOR_MODE.min;
  public static final Angle MAX_ANGLE = SENSOR_MODE.max;

  // Hardware
  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final int MOTOR_ID = 40;
  public static final boolean MOTOR_INVERTED = false;

  /** Motor rotations per turret rotation. */
  public static final double GEAR_RATIO = 32.0;

  /** Encoder A: the 13T encoder in CRT mode, or the only encoder in single mode. */
  public static final int ENCODER_A_ID = 41;

  /** Encoder B: the 14T encoder (CRT mode only). */
  public static final int ENCODER_B_ID = 42;

  public static final boolean ENCODER_A_CLOCKWISE_POSITIVE = true;
  public static final boolean ENCODER_B_CLOCKWISE_POSITIVE = true;
  public static final Angle ENCODER_A_OFFSET = Rotations.of(-0.321);
  public static final Angle ENCODER_B_OFFSET = Rotations.of(-0.044);

  // CRT gearing
  public static final int DRIVE_GEAR_TEETH = 80;
  public static final int ENCODER_A_TEETH = 13;
  public static final int ENCODER_B_TEETH = 14;

  /**
   * Largest encoder B error accepted as a match. Adjacent candidates are 0.071 encoder rotations
   * apart for 13T/14T, so keep this well under 0.035.
   */
  public static final Angle CRT_MATCH_TOLERANCE = Rotations.of(0.025);

  /**
   * Extra margin outside [MIN_ANGLE, MAX_ANGLE] searched by CRT so sensor noise or backlash at
   * either hardstop does not reject a valid boot angle. Well under the 2.275-rot repeat period.
   */
  public static final Angle CRT_SEARCH_MARGIN = Degrees.of(5.0);

  public static final CrtSolver.Config CRT_CONFIG =
      new CrtSolver.Config(
          (double) DRIVE_GEAR_TEETH / ENCODER_A_TEETH,
          (double) DRIVE_GEAR_TEETH / ENCODER_B_TEETH,
          MIN_ANGLE.minus(CRT_SEARCH_MARGIN),
          MAX_ANGLE.plus(CRT_SEARCH_MARGIN),
          CRT_MATCH_TOLERANCE);

  // Current limits
  public static final Current STATOR_LIMIT = Amps.of(40.0);
  public static final Current SUPPLY_LIMIT = Amps.of(30.0);

  // Slot 0 gains (position unit: turret rotations)
  public static final double KS = 0.20;
  public static final double KV = 3.5;
  public static final double KA = 0.05;
  public static final double KP = 60.0;
  public static final double KD = 1.5;

  public static final AngularVelocity CRUISE_VELOCITY = DegreesPerSecond.of(900.0);
  public static final AngularAcceleration ACCELERATION = DegreesPerSecondPerSecond.of(1800.0);

  // State machine
  public static final Angle TOLERANCE = Degrees.of(0.5);
  public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.05);
  public static final Time MOVE_TIMEOUT = Seconds.of(1.5);
  public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(2.0);
  public static final Current JAM_CURRENT = Amps.of(35.0);
  public static final Time JAM_DEBOUNCE = Seconds.of(0.4);

  // Status signal rates
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  // SysId
  public static final SysIdRoutine.Config SYSID_CONFIG =
      new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(2.0), Seconds.of(6.0));
  public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(15.0);

  // Simulation
  public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX44Foc(1);
  public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.1);
  public static final Angle SIM_STARTING_ANGLE = Degrees.of(0.0);
}
