package frc.robot.subsystems.doublearm;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Double-jointed arm hardware abstraction. The default methods do nothing (replay IO). */
public interface DoubleArmIO {
  @AutoLog
  class DoubleArmIOInputs {
    public boolean shoulderConnected = false;
    public boolean shoulderEncoderConnected = false;
    public boolean elbowConnected = false;
    public boolean elbowEncoderConnected = false;

    public Angle shoulderPosition = Radians.zero();
    public AngularVelocity shoulderVelocity = RadiansPerSecond.zero();
    public Voltage shoulderAppliedVoltage = Volts.zero();
    public Current shoulderStatorCurrent = Amps.zero();
    public Current shoulderSupplyCurrent = Amps.zero();
    public Temperature shoulderTemperature = Celsius.zero();

    public Angle elbowPosition = Radians.zero();
    public AngularVelocity elbowVelocity = RadiansPerSecond.zero();
    public Voltage elbowAppliedVoltage = Volts.zero();
    public Current elbowStatorCurrent = Amps.zero();
    public Current elbowSupplyCurrent = Amps.zero();
    public Temperature elbowTemperature = Celsius.zero();
  }

  default void updateInputs(DoubleArmIOInputs inputs) {}

  /** Motion Magic to a shoulder angle with a gravity feedforward. */
  default void setShoulderPosition(Angle angle, Voltage feedforward) {}

  /** Motion Magic to an elbow angle with a gravity feedforward. */
  default void setElbowPosition(Angle angle, Voltage feedforward) {}

  default void setShoulderVoltage(Voltage voltage) {}

  default void setElbowVoltage(Voltage voltage) {}

  /** Both joints neutral. */
  default void stop() {}

  default long getControlSends() {
    return 0;
  }
}
