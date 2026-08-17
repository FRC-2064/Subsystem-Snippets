package frc.robot;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.CommandScheduler;

/**
 * Main Robot class managing AdvantageKit logging and the Commands v3 OpMode scheduler.
 *
 * <p>Instead of a monolithic RobotContainer, robot behaviors and trigger bindings are
 * organized into modular {@link org.wpilib.opmode.OpMode} classes under {@code frc.robot.opmodes}.
 */
public class Robot extends LoggedRobot {

  @Override
  public void robotInit() {
    // Record metadata
    Logger.recordMetadata("ProjectName", "Subsystem-Snippets");
    Logger.recordMetadata("RuntimeMode", Constants.CURRENT_MODE.toString());

    // Configure AdvantageKit logging receivers
    switch (Constants.CURRENT_MODE) {
      case REAL:
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        break;
      case SIM:
        Logger.addDataReceiver(new NT4Publisher());
        break;
      case REPLAY:
        // Set log path for replay mode if applicable
        break;
    }

    // Start AdvantageKit logger
    Logger.start();
  }

  @Override
  public void robotPeriodic() {
    // Runs the Commands v3 scheduler (polls triggers, executes active coroutines, manages opmodes)
    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void autonomousInit() {}

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {}

  @Override
  public void teleopPeriodic() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void simulationInit() {}

  @Override
  public void simulationPeriodic() {}
}
