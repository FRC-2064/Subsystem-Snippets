package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.climberSubsystem.Climber.Goal;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Try deploying first. When we climb we use a different set of gains for the weight of the robot.
 */
@Teleop(name = "Climber Demo", group = "Examples")
public class ClimberDemoTeleopOpMode extends PeriodicOpMode {
    public ClimberDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        var climber = robot.climber;
        climber.bind(controller.y(), Goal.DEPLOY);
        climber.bind(controller.a(), Goal.CLIMB);
        climber.bind(controller.dpadDown(), Goal.STOW);
    }
}
