package frc.robot.subsystems.armSubsystem;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/**
 * The arm asks for an angle whether we're in sim or on the robot. In replay, we leave these methods
 * empty and AdvantageKit fills in the inputs from the log.
 */
public interface ArmIO {
    /** AdvantageKit generates ArmIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class ArmIOInputs {
        public boolean motorConnected;
        public boolean encoderConnected;

        /** Fused arm angle from the Talon. */
        public Angle position = Degrees.zero();

        public AngularVelocity velocity = DegreesPerSecond.zero();

        /** Raw CANcoder absolute angle, useful for verifying the magnet offset. */
        public Angle absolutePosition = Degrees.zero();

        public Voltage appliedVoltage = Volts.zero();
        public Current statorCurrent = Amps.zero();
        public Current supplyCurrent = Amps.zero();
        public Temperature temperature = Celsius.zero();
    }

    default void updateInputs(ArmIOInputs inputs) {}

    /** Move the arm to this angle using Motion Magic. */
    default void setPosition(Angle angle) {}

    /** Drive the arm with open-loop voltage (used during SysId). */
    default void setVoltage(Voltage voltage) {}

    /** Stop driving the motor. */
    default void stop() {}
}
