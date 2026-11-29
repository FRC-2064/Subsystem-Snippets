package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.doublearm.DoubleArm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.pivotelevator.PivotElevator;
import frc.robot.subsystems.rotatingintake.IntakePivot;
import frc.robot.subsystems.rotatingintake.IntakeRollers;
import frc.robot.superstructure.Superstructure.DesiredState;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Single-controller (port 0) teleop bindings for every snippet. Bindings only request goals; the
 * mechanisms' state machines do the rest.
 *
 * <ul>
 *   <li>Sticks: field-centric swerve; left stick click = X-lock brake.
 *   <li>Right trigger (held): 2026 superstructure intake + 2024 rotating ground intake.
 *   <li>Right bumper (held): 2026 superstructure shoot (shoot-on-the-move) + 2024 arm subwoofer.
 *   <li>Left bumper (held): 2026 superstructure outtake + 2024 arm amp.
 *   <li>Left trigger (held): 2023 double arm high cone.
 *   <li>A / B / X / Y: 2025 elevator and pivoting elevator L1–L4.
 *   <li>D-pad Up / Down / Left / Right: barge / stow / lower algae / upper algae (both elevators).
 *   <li>View: processor (both elevators); Right stick click: coral station (both elevators); Menu:
 *       pivoting elevator ground intake + arm intake.
 * </ul>
 */
@Teleop(name = "Default Teleop", group = "Competition")
public class DefaultTeleopOpMode extends PeriodicOpMode {
  private final CommandXboxController controller = new CommandXboxController(0);
  private final Robot robot;
  private final Command teleopDrive;

  public DefaultTeleopOpMode(Robot robot) {
    this.robot = robot;
    teleopDrive =
        robot.drive.fieldCentric(
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX());
    controller.leftStick().whileTrue(robot.drive.brake());

    controller
        .rightTrigger()
        .whileTrue(
            Command.parallel(
                    robot.superstructure.request(DesiredState.INTAKE),
                    robot.intakePivot.hold(IntakePivot.Goal.DEPLOYED),
                    robot.rotatingIntakeRollers.hold(IntakeRollers.Goal.INTAKE))
                .named("Intake All"));
    controller
        .rightBumper()
        .whileTrue(
            Command.parallel(
                    robot.superstructure.request(DesiredState.SHOOT),
                    robot.arm.hold(Arm.Goal.SUBWOOFER))
                .named("Shoot + Arm Subwoofer"));
    controller
        .leftBumper()
        .whileTrue(
            Command.parallel(
                    robot.superstructure.request(DesiredState.OUTTAKE),
                    robot.arm.hold(Arm.Goal.AMP))
                .named("Outtake + Arm Amp"));
    controller.leftTrigger().whileTrue(robot.doubleArm.hold(DoubleArm.Goal.HIGH_CONE));

    controller
        .a()
        .onTrue(
            Command.parallel(
                    robot.elevator.goTo(Elevator.Goal.L1),
                    robot.pivotElevator.goTo(PivotElevator.Goal.L1))
                .named("Elevators L1"));
    controller
        .b()
        .onTrue(
            Command.parallel(
                    robot.elevator.goTo(Elevator.Goal.L2),
                    robot.pivotElevator.goTo(PivotElevator.Goal.L2))
                .named("Elevators L2"));
    controller
        .x()
        .onTrue(
            Command.parallel(
                    robot.elevator.goTo(Elevator.Goal.L3),
                    robot.pivotElevator.goTo(PivotElevator.Goal.L3))
                .named("Elevators L3"));
    controller
        .y()
        .onTrue(
            Command.parallel(
                    robot.elevator.goTo(Elevator.Goal.L4),
                    robot.pivotElevator.goTo(PivotElevator.Goal.L4))
                .named("Elevators L4"));
    controller
        .dpadUp()
        .onTrue(
            Command.parallel(
                    robot.elevator.goTo(Elevator.Goal.BARGE),
                    robot.pivotElevator.goTo(PivotElevator.Goal.BARGE))
                .named("Elevators Barge"));
    controller
        .dpadDown()
        .onTrue(
            Command.parallel(
                    robot.elevator.goTo(Elevator.Goal.STOW),
                    robot.pivotElevator.goTo(PivotElevator.Goal.STOW))
                .named("Elevators Stow"));
    controller
        .dpadLeft()
        .onTrue(
            Command.parallel(
                    robot.elevator.goTo(Elevator.Goal.LOWER_ALGAE),
                    robot.pivotElevator.goTo(PivotElevator.Goal.LOWER_ALGAE))
                .named("Elevators Lower Algae"));
    controller
        .dpadRight()
        .onTrue(
            Command.parallel(
                    robot.elevator.goTo(Elevator.Goal.UPPER_ALGAE),
                    robot.pivotElevator.goTo(PivotElevator.Goal.UPPER_ALGAE))
                .named("Elevators Upper Algae"));
    controller
        .view()
        .onTrue(
            Command.parallel(
                    robot.elevator.goTo(Elevator.Goal.PROCESSOR),
                    robot.pivotElevator.goTo(PivotElevator.Goal.PROCESSOR))
                .named("Elevators Processor"));
    controller
        .rightStick()
        .onTrue(
            Command.parallel(
                    robot.elevator.goTo(Elevator.Goal.CORAL_STATION),
                    robot.pivotElevator.goTo(PivotElevator.Goal.CORAL_STATION))
                .named("Elevators Coral Station"));
    controller
        .menu()
        .onTrue(
            Command.parallel(
                    robot.pivotElevator.goTo(PivotElevator.Goal.GROUND_INTAKE),
                    robot.arm.goTo(Arm.Goal.INTAKE))
                .named("Ground Intake Pose"));
  }

  @Override
  public void start() {
    // Set as default command so releasing X-lock (brake) automatically resumes teleop driving.
    robot.drive.setDefaultCommand(teleopDrive);
  }

  @Override
  public void end() {
    robot.drive.setDefaultCommand(robot.drive.idleCommand());
    Scheduler.getDefault().cancel(teleopDrive);
  }
}
