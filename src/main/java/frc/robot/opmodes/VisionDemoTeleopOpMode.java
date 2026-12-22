package frc.robot.opmodes;

import static frc.robot.subsystems.shooterSubsystem.ShooterConstants.Shots.SHOT_MAP;
import static frc.robot.subsystems.visionSubsystem.VisionConstants.Offsets.*;
import static frc.robot.turretShooter.TurretShooterConstants.Field.BLUE_HUB;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import frc.robot.Robot;
import frc.robot.lib.AllianceFlip;
import frc.robot.subsystems.visionSubsystem.VisionCommands;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/** Try covering the camera while aiming. What changes if we're using the field pose instead? */
@Teleop(name = "Vision Demo", group = "Examples")
public class VisionDemoTeleopOpMode extends PeriodicOpMode {
    /** Example AprilTag ID on the 2026 REBUILT field used for single-tag aiming/standoff demos. */
    private static final int EXAMPLE_TAG_ID = 10;

    private final CommandXboxController controller = new CommandXboxController(0);
    private final Robot robot;
    private final Command teleopDrive;

    public VisionDemoTeleopOpMode(Robot robot) {
        this.robot = robot;
        DoubleSupplier forward = () -> -controller.getLeftY();
        DoubleSupplier left = () -> -controller.getLeftX();
        DoubleSupplier turn = () -> -controller.getRightX();

        teleopDrive = robot.drive.fieldCentric(forward, left, turn);
        robot.drive.bindBrake(controller.leftStick());

        var aim = new VisionCommands(robot.drive, robot.vision, forward, left);
        aim.bindAimAtTag(controller.leftBumper(), EXAMPLE_TAG_ID);
        aim.bindLiveAim(controller.rightTrigger(), EXAMPLE_TAG_ID);
        aim.bindApproach(controller.leftTrigger(), EXAMPLE_TAG_ID, DEFAULT_TAG_STANDOFF);
        aim.bindMovingAim(
                controller.rightBumper(),
                () -> AllianceFlip.apply(BLUE_HUB),
                d -> SHOT_MAP.get(Meters.of(d)).timeOfFlight().in(Seconds));

        // These offsets show how we'd line up in REEFSCAPE. Pick the tags for the station or reef
        // on the actual field.
        aim.bindLineup(controller.x(), REEF_LEFT_BRANCH);
        aim.bindLineup(controller.b(), REEF_RIGHT_BRANCH);
        aim.bindLineup(controller.y(), REEF_CENTER_ALGAE);
        aim.bindLineup(controller.a(), CORAL_STATION);
        aim.bindSeed(controller.menu());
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
