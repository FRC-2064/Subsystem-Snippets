package frc.robot.subsystems.pivotelevator;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Pivoting elevator hardware abstraction. The default methods do nothing (replay IO). */
public interface PivotElevatorIO {
  @AutoLog
  class PivotElevatorIOInputs {
    public boolean pivotLeaderConnected = false;
    public boolean pivotFollowerConnected = false;
    public boolean pivotEncoderConnected = false;
    public boolean telescopeLeaderConnected = false;
    public boolean telescopeFollowerConnected = false;
    public boolean wristConnected = false;
    public boolean wristEncoderConnected = false;

    /** True when the telescope leader rebooted since the last loop (position invalid). */
    public boolean telescopeReset = false;

    public Angle pivotPosition = Radians.zero();
    public AngularVelocity pivotVelocity = RadiansPerSecond.zero();
    public Voltage pivotAppliedVoltage = Volts.zero();
    public Current pivotStatorCurrent = Amps.zero();
    public Temperature pivotTemperature = Celsius.zero();

    public Distance telescopePosition = Meters.zero();
    public LinearVelocity telescopeVelocity = MetersPerSecond.zero();
    public Voltage telescopeAppliedVoltage = Volts.zero();
    public Current telescopeStatorCurrent = Amps.zero();
    public Temperature telescopeTemperature = Celsius.zero();

    public Angle wristPosition = Radians.zero();
    public AngularVelocity wristVelocity = RadiansPerSecond.zero();
    public Voltage wristAppliedVoltage = Volts.zero();
    public Current wristStatorCurrent = Amps.zero();
    public Temperature wristTemperature = Celsius.zero();
  }

  default void updateInputs(PivotElevatorIOInputs inputs) {}

  default void setPivotPosition(Angle angle, Voltage feedforward) {}

  default void setTelescopePosition(Distance extension, Voltage feedforward) {}

  default void setWristPosition(Angle angle, Voltage feedforward) {}

  default void setPivotVoltage(Voltage voltage) {}

  default void setTelescopeVoltage(Voltage voltage, boolean ignoreSoftLimits) {}

  default void setWristVoltage(Voltage voltage) {}

  /** Sets the telescope encoder position; returns true if the device acknowledged the write. */
  default boolean resetTelescopePosition(Distance extension) {
    return true;
  }

  /** All joints neutral (brake). */
  default void stop() {}
}
