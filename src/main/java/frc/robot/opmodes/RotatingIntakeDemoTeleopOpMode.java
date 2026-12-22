package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.rotatingIntakeSubsystem.IntakePivot;
import frc.robot.subsystems.rotatingIntakeSubsystem.IntakeRollers;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Try moving the intake and running the rollers separately. Then hold the right trigger to do both.
 */
@Teleop(name = "Rotating Intake Demo", group = "Examples")
public class RotatingIntakeDemoTeleopOpMode extends PeriodicOpMode {
    public RotatingIntakeDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        var intake = robot.intakePivot;
        var rollers = robot.rotatingIntakeRollers;
        intake.bind(controller.a(), IntakePivot.Goal.DEPLOYED);
        intake.bind(controller.b(), IntakePivot.Goal.HANDOFF);
        intake.bind(controller.dpadDown(), IntakePivot.Goal.STOW);

        intake.bindWhileHeld(controller.rightTrigger(), IntakePivot.Goal.DEPLOYED);
        rollers.bindWhileHeld(controller.rightTrigger(), IntakeRollers.Goal.INTAKE);
        rollers.bindWhileHeld(controller.rightBumper(), IntakeRollers.Goal.FEED);
        rollers.bindWhileHeld(controller.leftBumper(), IntakeRollers.Goal.EJECT);
    }
}
