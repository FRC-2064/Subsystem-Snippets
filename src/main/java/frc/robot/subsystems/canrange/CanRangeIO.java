package frc.robot.subsystems.canrange;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.signals.MeasurementHealthValue;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** CANrange hardware abstraction. Default methods are no-ops for AdvantageKit replay. */
public interface CanRangeIO {
  @AutoLog
  class CanRangeIOInputs {
    public boolean connected = false;
    public Distance distance = Meters.zero();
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
