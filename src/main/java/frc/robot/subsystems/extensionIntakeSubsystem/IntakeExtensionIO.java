package frc.robot.subsystems.extensionIntakeSubsystem;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/**
 * The intake slide asks for an extension whether we're in sim or on the robot. In replay, we leave
 * these methods empty and AdvantageKit fills in the inputs from the log.
 */
public interface IntakeExtensionIO {
    /** AdvantageKit generates IntakeExtensionIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class IntakeExtensionIOInputs {
        public boolean connected;
        public boolean motorReset;
        public Distance position = Inches.zero();
        public LinearVelocity velocity = InchesPerSecond.zero();
        public Voltage appliedVoltage = Volts.zero();
        public Current statorCurrent = Amps.zero();
        public Current supplyCurrent = Amps.zero();
        public Temperature temperature = Celsius.zero();
    }

    default void updateInputs(IntakeExtensionIOInputs inputs) {}

    /** Move the slide to this extension using Motion Magic. */
    default void setPosition(Distance extension) {}

    /** We only ignore the soft limits while homing, since we don't know our extension yet. */
    default void setVoltage(Voltage v, boolean ignoreSoftLimits) {}

    /** Stop driving the motor. */
    default void stop() {}

    /** Change the encoder reading without moving the slide. Return true if the reset worked. */
    default boolean resetPosition(Distance extension) {
        return true;
    }
}
