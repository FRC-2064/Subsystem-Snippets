package frc.robot.subsystems.extensionintake;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Intake slide hardware abstraction. The default methods do nothing (replay IO). */
public interface IntakeExtensionIO {
  @AutoLog
  class IntakeExtensionIOInputs {
    public boolean connected = false;

    /** True when the motor rebooted since the last loop; its position is no longer valid. */
    public boolean motorReset = false;

    public Distance position = Meters.zero();
    public LinearVelocity velocity = MetersPerSecond.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(IntakeExtensionIOInputs inputs) {}

  default void setPosition(Distance extension) {}

  default void setVoltage(Voltage voltage, boolean ignoreSoftLimits) {}

  default void stop() {}

  default void resetPosition(Distance extension) {}

  default long getControlSends() {
    return 0;
  }
}
