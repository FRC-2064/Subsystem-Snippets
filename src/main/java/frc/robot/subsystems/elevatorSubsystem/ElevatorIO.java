package frc.robot.subsystems.elevatorSubsystem;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/**
 * The elevator asks for a height whether we're in sim or on the robot. In replay, we leave these
 * methods empty and AdvantageKit fills in the inputs from the log.
 */
public interface ElevatorIO {
    /** AdvantageKit generates ElevatorIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class ElevatorIOInputs {
        public boolean leaderConnected;
        public boolean followerConnected;
        public boolean leaderReset;
        public Distance position = Feet.zero();
        public LinearVelocity velocity = FeetPerSecond.zero();
        public Voltage appliedVoltage = Volts.zero();
        public Current statorCurrent = Amps.zero();
        public Current supplyCurrent = Amps.zero();
        public Temperature temperature = Celsius.zero();
    }

    default void updateInputs(ElevatorIOInputs inputs) {}

    /** Move the carriage to this height using Motion Magic. */
    default void setPosition(Distance h) {}

    /** We only ignore the soft limits while homing, since we don't know our height yet. */
    default void setVoltage(Voltage v, boolean ignoreSoftLimits) {}

    /** Stop driving the motors. */
    default void stop() {}

    /** Change the encoder reading without moving the elevator. Return true if the reset worked. */
    default boolean resetPosition(Distance h) {
        return true;
    }
}
