package frc.robot.subsystems.extensionintake;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Intake roller hardware abstraction. The default methods do nothing (replay IO). */
public interface IntakeRollersIO {
  @AutoLog
  class IntakeRollersIOInputs {
    public boolean connected = false;
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(IntakeRollersIOInputs inputs) {}

  default void setVoltage(Voltage voltage) {}

  default void stop() {}

  default long getControlSends() {
    return 0;
  }
}
