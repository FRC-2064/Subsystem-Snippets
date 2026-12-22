package frc.robot.subsystems.indexerSubsystem;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/**
 * The indexer asks for spindexer and kicker voltages whether we're in sim or on the robot. In
 * replay, these default methods do nothing and AdvantageKit fills in the inputs from the log.
 */
public interface IndexerIO {
    /** AdvantageKit generates IndexerIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class IndexerIOInputs {
        public boolean spindexerConnected = false;
        public boolean kickerLeaderConnected = false;
        public boolean kickerFollowerConnected = false;

        public Angle spindexerPosition = Radians.zero();
        public AngularVelocity spindexerVelocity = RadiansPerSecond.zero();
        public Voltage spindexerAppliedVoltage = Volts.zero();
        public Current spindexerStatorCurrent = Amps.zero();
        public Temperature spindexerTemperature = Celsius.zero();

        public Angle kickerPosition = Radians.zero();
        public AngularVelocity kickerVelocity = RadiansPerSecond.zero();
        public Voltage kickerAppliedVoltage = Volts.zero();
        public Current kickerStatorCurrent = Amps.zero();
        public Temperature kickerTemperature = Celsius.zero();
    }

    default void updateInputs(IndexerIOInputs inputs) {}

    default void setSpindexerVoltage(Voltage voltage) {}

    default void setKickerVoltage(Voltage voltage) {}

    /** Coast both the spindexer and the kicker to a stop. */
    default void stop() {}
}
