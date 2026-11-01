package frc.robot.subsystems.turret;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Turret hardware abstraction. The default methods do nothing (replay IO). */
public interface TurretIO {
  @AutoLog
  class TurretIOInputs {
    public boolean motorConnected = false;
    public boolean encoderAConnected = false;

    /** Always true in single-CANcoder mode. */
    public boolean encoderBConnected = false;

    /** Whether the motor position is absolute (CRT solved, or single-CANcoder mode). */
    public boolean seeded = false;

    public Angle position = Radians.zero();
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public Angle encoderAAbsolute = Rotations.zero();
    public Angle encoderBAbsolute = Rotations.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(TurretIOInputs inputs) {}

  /** Motion Magic to an angle with a velocity feedforward (robot yaw compensation). */
  default void setPosition(Angle angle, Voltage feedforward) {}

  default void setVoltage(Voltage voltage) {}

  default void stop() {}

  /** Re-solves the absolute angle from the CANcoders (CRT mode). */
  default void reseed() {}

  default long getControlSends() {
    return 0;
  }
}
