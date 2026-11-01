package frc.robot.opmodes;

import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * Default Autonomous OpMode.
 *
 * <p>Annotated with {@link Autonomous} to enable automatic Driver Station registration. Manages
 * autonomous coroutine scheduling, trajectory execution, and mechanism coordination.
 */
@Autonomous(name = "Default Auto", group = "Autonomous")
public class DefaultAutoOpMode extends PeriodicOpMode {

  public DefaultAutoOpMode() {
    // Autonomous setup and configuration
  }

  @Override
  public void start() {
    // Schedule autonomous coroutines / routine commands
  }

  @Override
  public void periodic() {
    // Periodic autonomous updates if needed
  }

  @Override
  public void disabledPeriodic() {
    // Vision targeting, pre-match calibration, or auto selector previews
  }

  @Override
  public void end() {
    // Executed when autonomous ends
  }

  @Override
  public void close() {
    // Resource cleanup
  }
}
