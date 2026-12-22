package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.turretShooter.TurretShooter.Request;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/** Drive into range and watch when the shooter is ready. Aiming alone should never feed a ball. */
@Teleop(name = "Turret Shooter Demo", group = "Examples")
public class TurretShooterDemoTeleopOpMode extends PeriodicOpMode {
    private final Robot robot;
    private final Command teleopDrive;

    public TurretShooterDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        this.robot = robot;
        teleopDrive =
                robot.drive.fieldCentric(
                        () -> -controller.getLeftY(),
                        () -> -controller.getLeftX(),
                        () -> -controller.getRightX());
        robot.drive.bindBrake(controller.leftStick());

        robot.turretShooter.bindWhileHeld(controller.leftTrigger(), Request.AIM);
        robot.turretShooter.bindWhileHeld(controller.rightTrigger(), Request.SHOOT);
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
