package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.shooterSubsystem.Flywheel;
import frc.robot.subsystems.shooterSubsystem.Hood;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/** Run the flywheel and hood separately using the current shot. The indexer stays off. */
@Teleop(name = "Shooter Demo", group = "Examples")
public class ShooterDemoTeleopOpMode extends PeriodicOpMode {
    public ShooterDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        robot.flywheel.bindWhileHeld(controller.rightTrigger(), Flywheel.Goal.TRACKING);
        robot.hood.bindWhileHeld(controller.leftTrigger(), Hood.Goal.TRACKING);
    }
}
