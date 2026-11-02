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
 * Example teleop bindings for every snippet. Bindings only request goals; the mechanisms' state
 * machines do the rest.
 *
 * <ul>
 *   <li>Driver (port 0): field-centric swerve on the sticks, X-lock on left stick press; 2026
 *       superstructure — right trigger intake, right bumper shoot (shoot-on-the-move), left bumper
 *       outtake (all while held).
 *   <li>Operator (port 1): 2025 elevator on A/B/X/Y (L1–L4) and the D-pad (barge, stow, algae);
 *       2024 arm on the bumpers (hold amp / subwoofer); 2024 ground intake on the right trigger;
 *       2023 double arm on the left trigger (hold high cone).
 *   <li>Pivoting elevator (port 2): A/B/X/Y L1–L4; D-pad barge / stow / lower algae / upper algae;
 *       left bumper coral station; right bumper ground intake; view processor.
 * </ul>
 */
@Teleop(name = "Default Teleop", group = "Competition")
public class DefaultTeleopOpMode extends PeriodicOpMode {
  private final CommandXboxController driver = new CommandXboxController(0);
  private final CommandXboxController operator = new CommandXboxController(1);
  private final CommandXboxController pivotOperator = new CommandXboxController(2);
  private final Command teleopDrive;

  public DefaultTeleopOpMode(Robot robot) {
    teleopDrive =
        robot.drive.fieldCentric(
            () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX());
    driver.leftStick().whileTrue(robot.drive.brake());

    driver.rightTrigger().whileTrue(robot.superstructure.request(DesiredState.INTAKE));
    driver.rightBumper().whileTrue(robot.superstructure.request(DesiredState.SHOOT));
    driver.leftBumper().whileTrue(robot.superstructure.request(DesiredState.OUTTAKE));

    operator.a().onTrue(robot.elevator.goTo(Elevator.Goal.L1));
    operator.b().onTrue(robot.elevator.goTo(Elevator.Goal.L2));
    operator.x().onTrue(robot.elevator.goTo(Elevator.Goal.L3));
    operator.y().onTrue(robot.elevator.goTo(Elevator.Goal.L4));
    operator.dpadUp().onTrue(robot.elevator.goTo(Elevator.Goal.BARGE));
    operator.dpadDown().onTrue(robot.elevator.goTo(Elevator.Goal.STOW));
    operator.dpadLeft().onTrue(robot.elevator.goTo(Elevator.Goal.LOWER_ALGAE));
    operator.dpadRight().onTrue(robot.elevator.goTo(Elevator.Goal.UPPER_ALGAE));

    operator.leftBumper().whileTrue(robot.arm.hold(Arm.Goal.AMP));
    operator.rightBumper().whileTrue(robot.arm.hold(Arm.Goal.SUBWOOFER));

    operator
        .rightTrigger()
        .whileTrue(
            Command.parallel(
                    robot.intakePivot.hold(IntakePivot.Goal.DEPLOYED),
                    robot.rotatingIntakeRollers.hold(IntakeRollers.Goal.INTAKE))
                .named("Ground Intake"));

    operator.leftTrigger().whileTrue(robot.doubleArm.hold(DoubleArm.Goal.HIGH_CONE));

    pivotOperator.a().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.L1));
    pivotOperator.b().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.L2));
    pivotOperator.x().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.L3));
    pivotOperator.y().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.L4));
    pivotOperator.dpadUp().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.BARGE));
    pivotOperator.dpadDown().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.STOW));
    pivotOperator.dpadLeft().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.LOWER_ALGAE));
    pivotOperator.dpadRight().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.UPPER_ALGAE));
    pivotOperator.leftBumper().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.CORAL_STATION));
    pivotOperator.rightBumper().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.GROUND_INTAKE));
    pivotOperator.view().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.PROCESSOR));
  }

  @Override
  public void start() {
    Scheduler.getDefault().schedule(teleopDrive);
  }

  @Override
  public void end() {
    Scheduler.getDefault().cancel(teleopDrive);
  }
}
