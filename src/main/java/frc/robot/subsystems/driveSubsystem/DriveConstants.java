package frc.robot.subsystems.driveSubsystem;

import static org.wpilib.units.Units.*;

import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.*;

/**
 * Tuning and control settings on top of the Tuner X generated {@link TunerConstants}. Measure your
 * drivetrain and adjust the speed limits and deadband to match what your drivers like.
 */
public final class DriveConstants {
    public static final class Control {
        public static final LinearVelocity MAX_SPEED = TunerConstants.SPEED_AT_12_VOLTS;
        public static final AngularVelocity MAX_ANGULAR_RATE = RotationsPerSecond.of(0.75);

        // Ignore small stick drift below 10% of full speed.
        public static final double DEADBAND = 0.1;

        // Forward direction from each alliance's driver station.
        public static final Rotation2d BLUE_PERSPECTIVE = Rotation2d.ZERO;
        public static final Rotation2d RED_PERSPECTIVE = Rotation2d.PI;
    }

    public static final class SysId {
        public static final SysIdRoutine.Config TRANSLATION_SYSID =
                new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(4.0), Seconds.of(10.0));
        public static final SysIdRoutine.Config STEER_SYSID =
                new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(7.0), Seconds.of(10.0));

        // CTRE's rotation SysId passes rad/s through the voltage channel.
        public static final SysIdRoutine.Config ROTATION_SYSID =
                new SysIdRoutine.Config(
                        Volts.of(Math.PI / 6.0).per(Second), Volts.of(Math.PI), Seconds.of(10.0));
    }

    public static final class Simulation {
        // Run swerve physics faster than the 20 ms robot loop so module PID stays stable in sim.
        public static final Time SIM_LOOP_PERIOD = Milliseconds.of(4);
    }
}
