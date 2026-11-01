package frc.robot.opmodes.sysid;

import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * Base for SysId utility OpModes. Controller port 0: A/B quasistatic forward/reverse, X/Y dynamic
 * forward/reverse (while held), right bumper runs all four tests.
 */
public abstract class SysIdOpMode extends PeriodicOpMode {
  private final CommandXboxController controller = new CommandXboxController(0);

  protected SysIdOpMode(SysIdRoutine routine) {
    controller.a().whileTrue(routine.quasistatic(Direction.FORWARD));
    controller.b().whileTrue(routine.quasistatic(Direction.REVERSE));
    controller.x().whileTrue(routine.dynamic(Direction.FORWARD));
    controller.y().whileTrue(routine.dynamic(Direction.REVERSE));
    controller.rightBumper().onTrue(routine.all());
  }
}
