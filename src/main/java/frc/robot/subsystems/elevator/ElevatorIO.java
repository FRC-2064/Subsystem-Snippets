package frc.robot.subsystems.elevator;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Elevator hardware abstraction. The default methods do nothing, which is the replay IO. */
public interface ElevatorIO {
  @AutoLog
  class ElevatorIOInputs {
    public boolean leaderConnected = false;
    public boolean followerConnected = false;

    /** True when the leader rebooted since the last loop; its position is no longer valid. */
    public boolean leaderReset = false;

    public Distance position = Meters.zero();
    public LinearVelocity velocity = MetersPerSecond.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(ElevatorIOInputs inputs) {}

  /** Motion Magic to a height. Only sent when the height moves past the setpoint deadband. */
  default void setPosition(Distance height) {}

  /** Open-loop voltage, optionally ignoring the soft limits (homing). */
  default void setVoltage(Voltage voltage, boolean ignoreSoftLimits) {}

  /** Neutral output (brake mode holds the carriage). */
  default void stop() {}

  /** Tells the motor where the carriage is (after homing). */
  default void resetPosition(Distance height) {}

  /** Control requests sent since boot. */
  default long getControlSends() {
    return 0;
  }
}
