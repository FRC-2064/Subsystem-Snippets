package frc.robot.opmodes;

import frc.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/** Drive with the left stick, turn with the right and click the left stick to lock the wheels. */
@Teleop(name = "Drive Demo", group = "Examples")
public class DriveDemoTeleopOpMode extends PeriodicOpMode {
    private final Robot robot;
    private final Command teleopDrive;

    public DriveDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        this.robot = robot;
        teleopDrive =
                robot.drive.fieldCentric(
                        () -> -controller.getLeftY(),
                        () -> -controller.getLeftX(),
                        () -> -controller.getRightX());
        robot.drive.bindBrake(controller.leftStick());
    }

    @Override
    public void start() {
        robot.drive.setDefaultCommand(teleopDrive);
    }

    @Override
    public void end() {
        robot.drive.setDefaultCommand(robot.drive.idleCommand());
        Scheduler.getDefault().cancel(teleopDrive);
    }
}
