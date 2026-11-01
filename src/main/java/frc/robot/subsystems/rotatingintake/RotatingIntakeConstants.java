package frc.robot.subsystems.rotatingintake;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Rotating intake constants, sized for a 2024 Crescendo under-bumper ground intake.
 *
 * <p>Pivot angles are from horizontal (0 = level, positive = up toward stowed). The pivot CANcoder
 * is fused into the Kraken. PLACEHOLDER VALUES: tune on the real robot.
 */
public final class RotatingIntakeConstants {
  private RotatingIntakeConstants() {}

  /**
   * Intake geometry. Both use the Talon's Arm_Cosine gravity term; they differ in how much gravity
   * load and inertia the pivot sees.
   */
  public enum PivotType {
    /** Single pivot; the whole intake swings like an arm. */
    SLAPDOWN(0.35, KilogramSquareMeters.of(0.12), Inches.of(14.0)),
    /**
     * Parallel four-bar; the crank angle sets the gravity term, and the intake translates rather
     * than rotates, so less of its mass acts as rotational inertia.
     */
    FOUR_BAR(0.25, KilogramSquareMeters.of(0.08), Inches.of(10.0));

    /** Gravity feedforward at horizontal, volts. */
    public final double kG;

    public final MomentOfInertia simMoi;
    public final Distance simLength;

    PivotType(double kG, MomentOfInertia simMoi, Distance simLength) {
      this.kG = kG;
      this.simMoi = simMoi;
      this.simLength = simLength;
    }
  }

  /** Which intake this robot has. */
  public static final PivotType PIVOT_TYPE = PivotType.SLAPDOWN;

  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  /** Pivot constants. */
  public static final class Pivot {
    private Pivot() {}

    public static final int MOTOR_ID = 25;
    public static final int CANCODER_ID = 26;
    public static final boolean MOTOR_INVERTED = false;
    public static final boolean CANCODER_CLOCKWISE_POSITIVE = false;

    /** Set so the CANcoder reads 0 with the intake level. */
    public static final Angle CANCODER_OFFSET = Rotations.of(0.0);

    /** Motor rotations per pivot (or crank) rotation. */
    public static final double GEAR_RATIO = 45.0;

    public static final Angle MIN_ANGLE = Degrees.of(-10.0);
    public static final Angle MAX_ANGLE = Degrees.of(110.0);

    public static final Current STATOR_LIMIT = Amps.of(50.0);
    public static final Current SUPPLY_LIMIT = Amps.of(40.0);

    public static final double KS = 0.15;
    public static final double KV = 5.0;
    public static final double KA = 0.05;
    public static final double KP = 50.0;
    public static final double KD = 1.0;

    public static final AngularVelocity CRUISE_VELOCITY = RotationsPerSecond.of(1.5);
    public static final AngularAcceleration ACCELERATION = RotationsPerSecondPerSecond.of(5.0);

    public static final Angle TOLERANCE = Degrees.of(2.0);
    public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.05);
    public static final Angle SETPOINT_DEADBAND = Degrees.of(0.1);
    public static final Time MOVE_TIMEOUT = Seconds.of(1.5);
    public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(3.0);
    public static final Current JAM_CURRENT = Amps.of(40.0);
    public static final Time JAM_DEBOUNCE = Seconds.of(0.4);

    public static final SysIdRoutine.Config SYSID_CONFIG =
        new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3.0), Seconds.of(10.0));
    public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(10.0);

    public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
    public static final Angle SIM_STARTING_ANGLE = MAX_ANGLE;
  }

  /** Roller constants. */
  public static final class Rollers {
    private Rollers() {}

    public static final int MOTOR_ID = 27;
    public static final boolean MOTOR_INVERTED = false;

    /** Motor rotations per roller rotation. */
    public static final double GEAR_RATIO = 2.0;

    public static final Current STATOR_LIMIT = Amps.of(60.0);
    public static final Current SUPPLY_LIMIT = Amps.of(40.0);

    public static final Voltage INTAKE_VOLTAGE = Volts.of(8.0);
    public static final Voltage EJECT_VOLTAGE = Volts.of(-6.0);
    public static final Voltage HOLD_VOLTAGE = Volts.of(1.0);

    /** Current spikes during spin-up are ignored for this long. */
    public static final Time SPINUP_GRACE = Seconds.of(0.25);

    public static final Current PIECE_CURRENT = Amps.of(35.0);
    public static final AngularVelocity PIECE_VELOCITY = RotationsPerSecond.of(2.0);
    public static final Time PIECE_DEBOUNCE = Seconds.of(0.1);

    /** Ejecting this long clears the held piece. */
    public static final Time EJECT_TIME = Seconds.of(0.5);

    public static final SysIdRoutine.Config SYSID_CONFIG =
        new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(6.0), Seconds.of(8.0));

    public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
    public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.001);
  }
}
