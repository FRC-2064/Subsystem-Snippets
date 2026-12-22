package frc.robot.subsystems.shooterSubsystem;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/**
 * The hood asks for an angle whether we're in sim or on the robot. In replay, these default methods
 * do nothing and AdvantageKit fills in the inputs from the log.
 */
public interface HoodIO {
    /** AdvantageKit generates HoodIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class HoodIOInputs {
        public boolean motorConnected = false;
        public boolean encoderConnected = false;
        public Angle position = Radians.zero();
        public AngularVelocity velocity = RadiansPerSecond.zero();
        public Angle absolutePosition = Radians.zero();
        public Voltage appliedVoltage = Volts.zero();
        public Current statorCurrent = Amps.zero();
        public Current supplyCurrent = Amps.zero();
        public Temperature temperature = Celsius.zero();
    }

    default void updateInputs(HoodIOInputs inputs) {}

    /** Move the hood to this angle using Motion Magic. */
    default void setPosition(Angle angle) {}

    default void setVoltage(Voltage voltage) {}

    /** Stop driving the motor. */
    default void stop() {}
}
