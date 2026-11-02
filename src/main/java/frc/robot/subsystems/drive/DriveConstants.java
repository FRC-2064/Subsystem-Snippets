package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.*;

import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.*;

/** Drive constants beyond the Tuner X generated {@link TunerConstants}. */
public final class DriveConstants {
  private DriveConstants() {}

  public static final LinearVelocity MAX_SPEED = TunerConstants.kSpeedAt12Volts;
  public static final AngularVelocity MAX_ANGULAR_RATE = RotationsPerSecond.of(0.75);

  /** Joystick deadband as a fraction of full speed (2026: 10%). */
  public static final double DEADBAND = 0.1;

  /** Forward direction for each alliance's driver. */
  public static final Rotation2d BLUE_PERSPECTIVE = Rotation2d.ZERO;

  public static final Rotation2d RED_PERSPECTIVE = Rotation2d.PI;

  /** CTRE swerve sim step (runs faster than the robot loop so PID behaves). */
  public static final Time SIM_LOOP_PERIOD = Milliseconds.of(4);

  public static final SysIdRoutine.Config TRANSLATION_SYSID =
      new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(4.0), Seconds.of(10.0));
  public static final SysIdRoutine.Config STEER_SYSID =
      new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(7.0), Seconds.of(10.0));

  /** Rotation SysId passes rad/s through the volts channel (CTRE convention). */
  public static final SysIdRoutine.Config ROTATION_SYSID =
      new SysIdRoutine.Config(
          Volts.of(Math.PI / 6.0).per(Second), Volts.of(Math.PI), Seconds.of(10.0));
}
