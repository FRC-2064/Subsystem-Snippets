package frc.robot.subsystems.shooterSubsystem;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/**
 * The flywheel asks for a target speed whether we're in sim or on the robot. In replay, these
 * default methods do nothing and AdvantageKit fills in the inputs from the log.
 */
public interface FlywheelIO {
    /** AdvantageKit generates FlywheelIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class FlywheelIOInputs {
        public boolean leaderConnected = false;
        public boolean followerConnected = false;
        public Angle position = Radians.zero();
        public AngularVelocity velocity = RadiansPerSecond.zero();
        public Voltage appliedVoltage = Volts.zero();
        public Current statorCurrent = Amps.zero();
        public Current supplyCurrent = Amps.zero();
        public Temperature temperature = Celsius.zero();
    }

    default void updateInputs(FlywheelIOInputs inputs) {}

    /** Hold this speed using closed-loop velocity control. */
    default void setVelocity(AngularVelocity velocity) {}

    default void setVoltage(Voltage voltage) {}

    /** Coast the flywheel down instead of braking it hard. */
    default void stop() {}
}
