package frc.robot.subsystems.arm;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Arm hardware abstraction. The default methods do nothing, which is the replay IO. */
public interface ArmIO {
  @AutoLog
  class ArmIOInputs {
    public boolean motorConnected = false;
    public boolean encoderConnected = false;

    /** Fused arm angle from the Talon. */
    public Angle position = Radians.zero();

    public AngularVelocity velocity = RadiansPerSecond.zero();

    /** Raw CANcoder absolute angle, for checking the offset. */
    public Angle absolutePosition = Radians.zero();

    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(ArmIOInputs inputs) {}

  /** Motion Magic to an angle. Only sent when the angle moves past the setpoint deadband. */
  default void setPosition(Angle angle) {}

  default void setVoltage(Voltage voltage) {}

  default void stop() {}

  default long getControlSends() {
    return 0;
  }
}
