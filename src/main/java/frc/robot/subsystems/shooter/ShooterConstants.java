package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Shooter constants from 2064's 2026 REBUILT robot (two Kraken flywheel, Kraken X44 hood).
 * PLACEHOLDER VALUES beyond the 2026 numbers: tune on the robot.
 */
public final class ShooterConstants {
  private ShooterConstants() {}

  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  /**
   * Distance to target → flywheel speed, hood angle, time of flight. Example 2026-style points; the
   * times of flight are placeholders and must be measured.
   */
  public static final ShotMap SHOT_MAP =
      new ShotMap()
          .put(Meters.of(1.5), RPM.of(2600.0), Degrees.of(2.0), Seconds.of(0.55))
          .put(Meters.of(2.5), RPM.of(3000.0), Degrees.of(6.0), Seconds.of(0.75))
          .put(Meters.of(3.5), RPM.of(3500.0), Degrees.of(10.0), Seconds.of(0.95))
          .put(Meters.of(4.5), RPM.of(4000.0), Degrees.of(14.0), Seconds.of(1.15))
          .put(Meters.of(5.5), RPM.of(4600.0), Degrees.of(18.0), Seconds.of(1.35));

  /** Flywheel constants. */
  public static final class FlywheelConstants {
    private FlywheelConstants() {}

    public static final int LEADER_ID = 35;
    public static final int FOLLOWER_ID = 36;
    public static final boolean LEADER_INVERTED = true;
    public static final boolean FOLLOWER_OPPOSED = true;

    /** Motor rotations per flywheel rotation. */
    public static final double GEAR_RATIO = 1.0;

    public static final Current STATOR_LIMIT = Amps.of(100.0);
    public static final Current SUPPLY_LIMIT = Amps.of(60.0);

    // Slot 0 gains (velocity unit: flywheel rotations per second)
    public static final double KS = 0.20;
    public static final double KV = 0.12;
    public static final double KA = 0.01;
    public static final double KP = 0.30;

    public static final AngularVelocity MAX_VELOCITY = RPM.of(5500.0);
    public static final AngularVelocity TOLERANCE = RPM.of(100.0);
    public static final Time AT_SPEED_DEBOUNCE = Seconds.of(0.1);

    public static final SysIdRoutine.Config SYSID_CONFIG =
        new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(7.0), Seconds.of(10.0));

    /** SysId tests stop above this speed. */
    public static final AngularVelocity SYSID_MAX_VELOCITY = RPM.of(5000.0);

    public static final DCMotor SIM_MOTORS = DCMotor.getKrakenX60Foc(2);
    public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.002);
  }

  /** Hood constants. Hood angle 0 = flattest shot. */
  public static final class HoodConstants {
    private HoodConstants() {}

    public static final int MOTOR_ID = 37;
    public static final int CANCODER_ID = 38;
    public static final boolean MOTOR_INVERTED = false;
    public static final boolean CANCODER_CLOCKWISE_POSITIVE = false;
    public static final Angle CANCODER_OFFSET = Rotations.of(0.0);

    /** Motor rotations per hood rotation (24:12 then 160:10). */
    public static final double GEAR_RATIO = (24.0 / 12.0) * (160.0 / 10.0);

    public static final Angle MIN_ANGLE = Degrees.of(0.0);
    public static final Angle MAX_ANGLE = Degrees.of(19.5);

    /** Hood angle at which its center of mass is level (for Arm_Cosine). */
    public static final Angle GRAVITY_OFFSET = Degrees.of(-30.0);

    public static final Current STATOR_LIMIT = Amps.of(20.0);
    public static final Current SUPPLY_LIMIT = Amps.of(20.0);

    public static final double KS = 0.10;
    public static final double KG = 0.10;
    public static final double KV = 3.0;
    public static final double KA = 0.02;
    public static final double KP = 120.0;
    public static final double KD = 1.0;

    public static final AngularVelocity CRUISE_VELOCITY = DegreesPerSecond.of(900.0);
    public static final AngularAcceleration ACCELERATION = DegreesPerSecondPerSecond.of(1800.0);

    public static final Angle TOLERANCE = Degrees.of(0.5);
    public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.05);
    public static final Time MOVE_TIMEOUT = Seconds.of(1.0);
    public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(2.0);
    public static final Current JAM_CURRENT = Amps.of(18.0);
    public static final Time JAM_DEBOUNCE = Seconds.of(0.3);

    public static final SysIdRoutine.Config SYSID_CONFIG =
        new SysIdRoutine.Config(Volts.of(0.25).per(Second), Volts.of(1.0), Seconds.of(5.0));
    public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(2.0);

    public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX44Foc(1);
    public static final Distance SIM_LENGTH = Inches.of(6.0);
    public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.007);
  }
}
