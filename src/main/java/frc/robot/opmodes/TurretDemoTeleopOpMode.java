package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.turretSubsystem.Turret.Goal;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * The turret tracks the hub as we drive. Hold A to center it and release to go back to tracking.
 */
@Teleop(name = "Turret Demo", group = "Examples")
public class TurretDemoTeleopOpMode extends PeriodicOpMode {
    private final Robot robot;
    private final Command teleopDrive;

    public TurretDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        this.robot = robot;
        teleopDrive =
                robot.drive.fieldCentric(
                        () -> -controller.getLeftY(),
                        () -> -controller.getLeftX(),
                        () -> -controller.getRightX());
        robot.drive.bindBrake(controller.leftStick());

        robot.turret.bindWhileHeld(controller.a(), Goal.CENTER);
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
