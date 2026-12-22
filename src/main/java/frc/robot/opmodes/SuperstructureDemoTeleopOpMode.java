package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.superstructure.Superstructure.DesiredState;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * One intake request should move the extension and start the rollers. Watch what changes when we
 * shoot.
 */
@Teleop(name = "Superstructure Demo", group = "Examples")
public class SuperstructureDemoTeleopOpMode extends PeriodicOpMode {
    public SuperstructureDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        robot.superstructure.bindWhileHeld(controller.rightTrigger(), DesiredState.INTAKE);
        robot.superstructure.bindWhileHeld(controller.rightBumper(), DesiredState.SHOOT);
        robot.superstructure.bindWhileHeld(controller.leftBumper(), DesiredState.OUTTAKE);
    }
}
