package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Flywheel hardware abstraction. The default methods do nothing (replay IO). */
public interface FlywheelIO {
  @AutoLog
  class FlywheelIOInputs {
    public boolean leaderConnected = false;
    public boolean followerConnected = false;
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(FlywheelIOInputs inputs) {}

  /** Closed-loop velocity. Only sent when the target moves past the setpoint deadband. */
  default void setVelocity(AngularVelocity velocity) {}

  default void setVoltage(Voltage voltage) {}

  /** Neutral output; the flywheel coasts down. */
  default void stop() {}

  default long getControlSends() {
    return 0;
  }
}
