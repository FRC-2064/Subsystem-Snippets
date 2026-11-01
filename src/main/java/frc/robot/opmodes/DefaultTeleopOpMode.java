package frc.robot.opmodes;

import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Default Teleoperated OpMode.
 *
 * <p>Annotated with {@link Teleop} to enable automatic Driver Station registration. Manages
 * teleop-specific trigger bindings, driver controls, and default mechanism behavior.
 */
@Teleop(name = "Default Teleop", group = "Competition")
public class DefaultTeleopOpMode extends PeriodicOpMode {

  public DefaultTeleopOpMode() {
    // Configure controller bindings and trigger scopes for teleop
    configureBindings();
  }

  private void configureBindings() {
    // Bind driver and operator controllers to Commands v3 actions here
  }

  @Override
  public void start() {
    // Executed once when teleop mode is enabled
  }

  @Override
  public void periodic() {
    // Periodic teleop logic if not handled directly by commands/triggers
  }

  @Override
  public void disabledPeriodic() {
    // Periodic processing while selected on the Driver Station but robot is disabled
  }

  @Override
  public void end() {
    // Executed when teleop ends or when switching opmodes
  }

  @Override
  public void close() {
    // Resource cleanup when opmode is discarded
  }
}
