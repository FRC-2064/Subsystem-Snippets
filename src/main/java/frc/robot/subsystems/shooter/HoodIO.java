package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Hood hardware abstraction. The default methods do nothing (replay IO). */
public interface HoodIO {
  @AutoLog
  class HoodIOInputs {
    public boolean motorConnected = false;
    public boolean encoderConnected = false;
    public Angle position = Radians.zero();
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public Angle absolutePosition = Radians.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(HoodIOInputs inputs) {}

  default void setPosition(Angle angle) {}

  default void setVoltage(Voltage voltage) {}

  default void stop() {}

  default long getControlSends() {
    return 0;
  }
}
