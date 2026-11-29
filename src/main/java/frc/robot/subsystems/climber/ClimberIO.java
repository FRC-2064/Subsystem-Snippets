package frc.robot.subsystems.climber;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Climber hardware abstraction. Default methods are no-ops for AdvantageKit replay. */
public interface ClimberIO {
  @AutoLog
  class ClimberIOInputs {
    public boolean leaderConnected = false;
    public boolean followerConnected = false;
    public boolean leaderReset = false;
    public Distance position = Meters.zero();
    public LinearVelocity velocity = MetersPerSecond.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
    public boolean ratchetEngaged = true;
  }

  default void updateInputs(ClimberIOInputs inputs) {}

  /** Motion Magic to an extension using either the unloaded (0) or climbing-load (1) gain slot. */
  default void setPosition(Distance extension, int slot) {}

  /** Open-loop voltage, optionally bypassing soft limits (for homing). */
  default void setVoltage(Voltage voltage, boolean ignoreSoftLimits) {}

  /** Neutral output (brake mode + ratchet holds the climb). */
  default void stop() {}

  /** Engages (true) or disengages (false) the optional mechanical ratchet servo. */
  default void setRatchetEngaged(boolean engaged) {}

  /** Resets the leader's position after homing; returns true if acknowledged. */
  default boolean resetPosition(Distance extension) {
    return true;
  }
}
