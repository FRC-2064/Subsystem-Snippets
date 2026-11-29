package frc.robot.subsystems.indexer;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Indexer hardware abstraction. The default methods do nothing (replay IO). */
public interface IndexerIO {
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

  /** Both neutral (coast). */
  default void stop() {}
}
