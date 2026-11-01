package frc.robot.subsystems.extensionintake;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Extension intake constants from 2064's 2026 REBUILT robot: a rack-and-pinion slide (14T, 10 DP
 * pinion, 12:1) with rollers. PLACEHOLDER VALUES beyond the 2026 geometry: tune on the robot.
 */
public final class ExtensionIntakeConstants {
  private ExtensionIntakeConstants() {}

  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  /** Slide constants. */
  public static final class Extension {
    private Extension() {}

    public static final int MOTOR_ID = 30;
    public static final boolean MOTOR_INVERTED = false;

    /** Motor rotations per pinion rotation. */
    public static final double GEAR_RATIO = 12.0;

    /** 14T pinion at 10 DP. */
    public static final Distance PINION_PITCH_DIAMETER = Inches.of(1.4);

    public static final Distance DISTANCE_PER_ROTATION =
        Meters.of(Math.PI * PINION_PITCH_DIAMETER.in(Meters));

    public static final Distance MIN_EXTENSION = Inches.of(0.0);
    public static final Distance MAX_EXTENSION = Inches.of(4.5);

    public static final Current STATOR_LIMIT = Amps.of(50.0);
    public static final Current SUPPLY_LIMIT = Amps.of(40.0);

    // Slot 0 gains (position unit: meters of extension)
    public static final double KS = 0.15;
    public static final double KV = 6.0;
    public static final double KA = 0.05;
    public static final double KP = 120.0;
    public static final double KD = 1.0;

    public static final LinearVelocity CRUISE_VELOCITY = InchesPerSecond.of(40.0);
    public static final LinearAcceleration ACCELERATION = InchesPerSecondPerSecond.of(200.0);

    public static final Distance TOLERANCE = Inches.of(0.15);
    public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.05);
    public static final Distance SETPOINT_DEADBAND = Inches.of(0.02);
    public static final Time MOVE_TIMEOUT = Seconds.of(1.5);
    public static final LinearVelocity STALL_VELOCITY = InchesPerSecond.of(0.3);
    public static final Current JAM_CURRENT = Amps.of(40.0);
    public static final Time JAM_DEBOUNCE = Seconds.of(0.4);

    public static final Voltage HOMING_VOLTAGE = Volts.of(-1.0);
    public static final Current HOMING_CURRENT = Amps.of(20.0);
    public static final Time HOMING_DEBOUNCE = Seconds.of(0.2);
    public static final Time HOMING_TIMEOUT = Seconds.of(3.0);

    public static final SysIdRoutine.Config SYSID_CONFIG =
        new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(2.0), Seconds.of(5.0));
    public static final Distance SYSID_LIMIT_MARGIN = Inches.of(0.5);

    public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
    public static final Mass SIM_MASS = Pounds.of(6.0);
  }

  /** Roller constants. */
  public static final class Rollers {
    private Rollers() {}

    public static final int MOTOR_ID = 31;
    public static final boolean MOTOR_INVERTED = false;
    public static final double GEAR_RATIO = 1.5;

    public static final Current STATOR_LIMIT = Amps.of(60.0);
    public static final Current SUPPLY_LIMIT = Amps.of(40.0);

    public static final Voltage INTAKE_VOLTAGE = Volts.of(7.8);
    public static final Voltage EJECT_VOLTAGE = Volts.of(-3.0);
    public static final Voltage HOLD_VOLTAGE = Volts.of(0.0);

    public static final Time SPINUP_GRACE = Seconds.of(0.25);
    public static final Current PIECE_CURRENT = Amps.of(40.0);
    public static final AngularVelocity PIECE_VELOCITY = RotationsPerSecond.of(2.0);
    public static final Time PIECE_DEBOUNCE = Seconds.of(0.1);
    public static final Time EJECT_TIME = Seconds.of(0.5);

    public static final SysIdRoutine.Config SYSID_CONFIG =
        new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(6.0), Seconds.of(8.0));

    public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
    public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.001);
  }
}
