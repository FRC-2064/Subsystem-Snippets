package frc.robot.subsystems.climberSubsystem;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/**
 * The climber asks for an extension and a ratchet state whether we're in sim or on the robot. In
 * replay, we leave these methods empty and AdvantageKit fills in the inputs from the log.
 */
public interface ClimberIO {
    /** AdvantageKit generates ClimberIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class ClimberIOInputs {
        public boolean leaderConnected;
        public boolean followerConnected;
        public boolean leaderReset;
        public Distance position = Feet.zero();
        public LinearVelocity velocity = FeetPerSecond.zero();
        public Voltage appliedVoltage = Volts.zero();
        public Current statorCurrent = Amps.zero();
        public Current supplyCurrent = Amps.zero();
        public Temperature temperature = Celsius.zero();
        public boolean ratchetEngaged = true;
    }

    default void updateInputs(ClimberIOInputs inputs) {}

    /** Move the winch to this extension using Slot 0 (unloaded) or Slot 1 (climbing under load). */
    default void setPosition(Distance extension, int slot) {}

    /** We only ignore the soft limits while homing, since we don't know our extension yet. */
    default void setVoltage(Voltage v, boolean ignoreSoftLimits) {}

    /** Stop driving the motors. Brake mode and the ratchet keep the robot hanging. */
    default void stop() {}

    /** Engage or release the mechanical ratchet pawl on the winch. */
    default void setRatchetEngaged(boolean engaged) {}

    /** Change the encoder reading without moving the winch. Return true if the reset worked. */
    default boolean resetPosition(Distance extension) {
        return true;
    }
}
