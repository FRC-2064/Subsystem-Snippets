package frc.robot.subsystems.extensionIntakeSubsystem;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/**
 * The intake rollers ask for a voltage whether we're in sim or on the robot. In replay, we leave
 * these methods empty and AdvantageKit fills in the inputs from the log.
 */
public interface IntakeRollersIO {
    /** AdvantageKit generates IntakeRollersIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class IntakeRollersIOInputs {
        public boolean connected;
        public Angle position = Rotations.zero();
        public AngularVelocity velocity = RotationsPerSecond.zero();
        public Voltage appliedVoltage = Volts.zero();
        public Current statorCurrent = Amps.zero();
        public Current supplyCurrent = Amps.zero();
        public Temperature temperature = Celsius.zero();
    }

    default void updateInputs(IntakeRollersIOInputs inputs) {}

    /** Spin the rollers at this voltage. */
    default void setVoltage(Voltage v) {}

    /** Stop driving the roller motor. */
    default void stop() {}
}
