package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * Global Constants for the Robot application.
 *
 * <p>Contains robot mode definitions, loop periods, CAN bus identifiers,
 * and global operational configuration flags.
 */
public final class Constants {
  private Constants() {}

  /** Execution mode of the robot project. */
  public enum Mode {
    /** Running on a physical robot. */
    REAL,

    /** Running in WPILib simulation physics. */
    SIM,

    /** Replaying from an AdvantageKit log file. */
    REPLAY
  }

  /** Current robot execution mode. Automatically switches based on environment. */
  public static final Mode CURRENT_MODE =
      RobotBase.isReal() ? Mode.REAL : Mode.SIM;

  /** Standard robot loop period in seconds (20ms / 50Hz). */
  public static final double LOOP_PERIOD_SECS = 0.020;

  /** CAN Bus Name definitions. */
  public static final class CAN {
    public static final String RIO_BUS = "rio";
    public static final String CANIVORE_BUS = "canivore";
  }

  /** Global telemetry tuning flag (disable during competition matches for optimal loop timing). */
  public static final boolean TUNING_MODE = true;
}
