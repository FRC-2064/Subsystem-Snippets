package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.doubleArmSubsystem.DoubleArm.Goal;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/** Watch the shoulder and elbow move together to put the end of the arm at a scoring position. */
@Teleop(name = "Double Arm Demo", group = "Examples")
public class DoubleArmDemoTeleopOpMode extends PeriodicOpMode {
    public DoubleArmDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        var arm = robot.doubleArm;
        arm.bind(controller.a(), Goal.GROUND_CUBE);
        arm.bind(controller.b(), Goal.GROUND_CONE);
        arm.bind(controller.x(), Goal.HIGH_CUBE);
        arm.bind(controller.y(), Goal.HIGH_CONE);
        arm.bind(controller.dpadDown(), Goal.STOW);
    }
}
