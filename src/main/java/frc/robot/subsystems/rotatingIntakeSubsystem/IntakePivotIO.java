package frc.robot.subsystems.rotatingIntakeSubsystem;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/**
 * The intake pivot asks for an angle whether we're in sim or on the robot. In replay, we leave
 * these methods empty and AdvantageKit fills in the inputs from the log.
 */
public interface IntakePivotIO {
    /** AdvantageKit generates IntakePivotIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class IntakePivotIOInputs {
        public boolean motorConnected;
        public boolean encoderConnected;
        public Angle position = Degrees.zero();
        public AngularVelocity velocity = DegreesPerSecond.zero();
        public Angle absolutePosition = Degrees.zero();
        public Voltage appliedVoltage = Volts.zero();
        public Current statorCurrent = Amps.zero();
        public Current supplyCurrent = Amps.zero();
        public Temperature temperature = Celsius.zero();
    }

    default void updateInputs(IntakePivotIOInputs inputs) {}

    /** Move the pivot to this angle from horizontal using Motion Magic. */
    default void setPosition(Angle angle) {}

    /** Drive the pivot directly with open-loop voltage (used by SysId). */
    default void setVoltage(Voltage v) {}

    /** Stop driving the pivot motor. */
    default void stop() {}
}
