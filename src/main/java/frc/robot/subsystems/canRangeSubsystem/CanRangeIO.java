package frc.robot.subsystems.canRangeSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.signals.MeasurementHealthValue;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** We log the reading and the detection bit so we can check the threshold after a match. */
public interface CanRangeIO {
    @AutoLog
    class CanRangeIOInputs {
        public boolean connected = false;
        public Distance distance = Feet.zero();
        public boolean hardwareDetected = false;
        public double signalStrength = 0.0;
        public double ambientSignal = 0.0;
        public MeasurementHealthValue health = MeasurementHealthValue.Bad;
        public Voltage supplyVoltage = Volts.zero();
    }

    default void updateInputs(CanRangeIOInputs inputs) {}

    /** Overrides simulated target distance (no-op on real hardware; handy for sim testing). */
    default void setSimulatedDistance(Distance distance) {}
}
