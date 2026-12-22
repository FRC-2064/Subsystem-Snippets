package frc.robot.subsystems.turretSubsystem;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/**
 * The turret asks for an angle whether we're in sim or on the robot. In replay, these default
 * methods do nothing and AdvantageKit fills in the inputs from the log.
 */
public interface TurretIO {
    /** AdvantageKit generates TurretIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class TurretIOInputs {
        public boolean motorConnected = false;
        public boolean encoderAConnected = false;

        /** Always true in single-CANcoder mode. */
        public boolean encoderBConnected = false;

        /** True once the motor knows its absolute angle (CRT solved, or single-CANcoder mode). */
        public boolean seeded = false;

        public Angle position = Radians.zero();
        public AngularVelocity velocity = RadiansPerSecond.zero();
        public Angle encoderAAbsolute = Rotations.zero();
        public Angle encoderBAbsolute = Rotations.zero();
        public Voltage appliedVoltage = Volts.zero();
        public Current statorCurrent = Amps.zero();
        public Current supplyCurrent = Amps.zero();
        public Temperature temperature = Celsius.zero();
    }

    default void updateInputs(TurretIOInputs inputs) {}

    /** Move to this angle with Motion Magic plus a velocity feedforward for moving targets. */
    default void setPosition(Angle angle, Voltage feedforward) {}

    default void setVoltage(Voltage voltage) {}

    /** Stop driving the motor. */
    default void stop() {}

    /** Re-solve the absolute angle from the CANcoders in CRT mode. */
    default void reseed() {}
}
