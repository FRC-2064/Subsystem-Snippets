package frc.robot.opmodes;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import frc.robot.Robot;
import frc.robot.lib.AllianceFlip;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.vision.VisionCommands;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.turretshooter.TurretShooterConstants;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Example teleop OpMode demonstrating every vision-assisted driving pattern alongside continuous
 * AprilTag odometry fusion (which runs automatically inside {@link Robot#vision}):
 *
 * <ul>
 *   <li><b>Sticks:</b> field-centric swerve; left stick click = X-lock brake.
 *   <li><b>Right bumper (held):</b> Shooting game — fixed-shooter shoot-on-the-move chassis aim at
 *       the alliance-flipped hub target while driving.
 *   <li><b>Left bumper (held):</b> Aim at a specific AprilTag using fused field pose (immune to
 *       brief camera occlusions).
 *   <li><b>Right trigger (held):</b> Direct live-camera visual servo aim at a specific AprilTag
 *       using raw camera {@code tx}.
 *   <li><b>Left trigger (held):</b> Drive to a specific standoff distance (2.0 m) from an AprilTag
 *       while facing it.
 *   <li><b>X / B / Y (held):</b> 2025 Reefscape pick-and-place lineups (left branch, right branch,
 *       center algae) to the nearest AprilTag.
 *   <li><b>A (held):</b> 2025 Reefscape rear-facing coral station lineup to the nearest AprilTag.
 *   <li><b>Menu (pressed):</b> One-shot odometry pose seed from the latest accepted vision pose.
 * </ul>
 */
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
    controller.leftStick().whileTrue(robot.drive.brake());

    // Shooting game: fixed-shooter shoot-on-the-move chassis aim using ShotMap time-of-flight.
    controller
        .rightBumper()
        .whileTrue(
            VisionCommands.aimAtTargetOnTheMove(
                robot.drive,
                () -> AllianceFlip.apply(TurretShooterConstants.BLUE_HUB),
                distMeters ->
                    ShooterConstants.SHOT_MAP.get(Meters.of(distMeters)).timeOfFlight().in(Seconds),
                Rotation2d.ZERO,
                forward,
                left));

    // Aim at a specific AprilTag (field-pose backed).
    controller
        .leftBumper()
        .whileTrue(VisionCommands.aimAtTag(robot.drive, EXAMPLE_TAG_ID, forward, left));

    // Aim at a specific AprilTag (direct live-camera visual servoing off tx).
    controller
        .rightTrigger()
        .whileTrue(
            VisionCommands.visualServoAimAtTag(
                robot.drive, robot.vision, EXAMPLE_TAG_ID, Rotation2d.ZERO, forward, left));

    // Approach to a specific standoff distance (2.0 m) from a specific AprilTag.
    controller
        .leftTrigger()
        .whileTrue(
            VisionCommands.approachTagToDistance(
                robot.drive,
                EXAMPLE_TAG_ID,
                VisionConstants.DEFAULT_TAG_STANDOFF,
                Rotation2d.ZERO));

    // Pick-and-place lineups (2025 Reefscape style: pass alliance reef tag IDs in a season robot).
    controller
        .x()
        .whileTrue(
            VisionCommands.alignToNearestTag(
                robot.drive, robot.vision, VisionConstants.REEF_LEFT_BRANCH));
    controller
        .b()
        .whileTrue(
            VisionCommands.alignToNearestTag(
                robot.drive, robot.vision, VisionConstants.REEF_RIGHT_BRANCH));
    controller
        .y()
        .whileTrue(
            VisionCommands.alignToNearestTag(
                robot.drive, robot.vision, VisionConstants.REEF_CENTER_ALGAE));
    controller
        .a()
        .whileTrue(
            VisionCommands.alignToNearestTag(
                robot.drive, robot.vision, VisionConstants.CORAL_STATION));

    // Manual odometry re-seed from vision.
    controller.menu().onTrue(VisionCommands.seedOdometryFromVision(robot.drive, robot.vision));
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
