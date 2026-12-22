package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.armSubsystem.Arm.Goal;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/** Compare the angle we use to shoot from the subwoofer to the one we use at the podium. */
@Teleop(name = "Arm Demo", group = "Examples")
public class ArmDemoTeleopOpMode extends PeriodicOpMode {
    public ArmDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        var arm = robot.arm;
        arm.bind(controller.a(), Goal.INTAKE);
        arm.bind(controller.b(), Goal.SUBWOOFER);
        arm.bind(controller.x(), Goal.PODIUM);
        arm.bind(controller.y(), Goal.AMP);
        arm.bind(controller.dpadDown(), Goal.STOW);
    }
}
