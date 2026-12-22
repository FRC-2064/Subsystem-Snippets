package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.extensionIntakeSubsystem.IntakeExtension;
import frc.robot.subsystems.extensionIntakeSubsystem.IntakeRollers;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Try moving the intake and running the rollers separately. Then hold the right trigger to do both.
 */
@Teleop(name = "Extension Intake Demo", group = "Examples")
public class ExtensionIntakeDemoTeleopOpMode extends PeriodicOpMode {
    public ExtensionIntakeDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        var intake = robot.intakeExtension;
        var rollers = robot.extensionIntakeRollers;
        intake.bind(controller.a(), IntakeExtension.Goal.INTAKE);
        intake.bind(controller.b(), IntakeExtension.Goal.AGITATE);
        intake.bind(controller.dpadDown(), IntakeExtension.Goal.STOW);

        intake.bindWhileHeld(controller.rightTrigger(), IntakeExtension.Goal.INTAKE);
        rollers.bindWhileHeld(controller.rightTrigger(), IntakeRollers.Goal.INTAKE);
        rollers.bindWhileHeld(controller.rightBumper(), IntakeRollers.Goal.FEED);
        rollers.bindWhileHeld(controller.leftBumper(), IntakeRollers.Goal.EJECT);
    }
}
