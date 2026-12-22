package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.armSubsystem.Arm;
import frc.robot.subsystems.doubleArmSubsystem.DoubleArm;
import frc.robot.subsystems.elevatorSubsystem.Elevator;
import frc.robot.subsystems.pivotElevatorSubsystem.PivotElevator;
import frc.robot.subsystems.rotatingIntakeSubsystem.IntakePivot;
import frc.robot.subsystems.rotatingIntakeSubsystem.IntakeRollers;
import frc.robot.superstructure.Superstructure.DesiredState;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * We put several examples on one controller here. Try the individual demos to see what each
 * mechanism does on its own.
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
        robot.drive.bindBrake(controller.leftStick());

        // The same trigger runs both intake examples.
        robot.superstructure.bindWhileHeld(controller.rightTrigger(), DesiredState.INTAKE);
        robot.intakePivot.bindWhileHeld(controller.rightTrigger(), IntakePivot.Goal.DEPLOYED);
        robot.rotatingIntakeRollers.bindWhileHeld(
                controller.rightTrigger(), IntakeRollers.Goal.INTAKE);
        robot.superstructure.bindWhileHeld(controller.rightBumper(), DesiredState.SHOOT);
        robot.superstructure.bindWhileHeld(controller.leftBumper(), DesiredState.OUTTAKE);

        robot.arm.bindWhileHeld(controller.rightBumper(), Arm.Goal.SUBWOOFER);
        robot.arm.bindWhileHeld(controller.leftBumper(), Arm.Goal.AMP);
        robot.arm.bind(controller.menu(), Arm.Goal.INTAKE);
        robot.doubleArm.bindWhileHeld(controller.leftTrigger(), DoubleArm.Goal.HIGH_CONE);

        robot.elevator.bind(controller.a(), Elevator.Goal.L1);
        robot.elevator.bind(controller.b(), Elevator.Goal.L2);
        robot.elevator.bind(controller.x(), Elevator.Goal.L3);
        robot.elevator.bind(controller.y(), Elevator.Goal.L4);
        robot.elevator.bind(controller.dpadUp(), Elevator.Goal.BARGE);
        robot.elevator.bind(controller.dpadDown(), Elevator.Goal.STOW);
        robot.elevator.bind(controller.dpadLeft(), Elevator.Goal.LOWER_ALGAE);
        robot.elevator.bind(controller.dpadRight(), Elevator.Goal.UPPER_ALGAE);
        robot.elevator.bind(controller.view(), Elevator.Goal.PROCESSOR);
        robot.elevator.bind(controller.rightStick(), Elevator.Goal.CORAL_STATION);

        robot.pivotElevator.bind(controller.a(), PivotElevator.Goal.L1);
        robot.pivotElevator.bind(controller.b(), PivotElevator.Goal.L2);
        robot.pivotElevator.bind(controller.x(), PivotElevator.Goal.L3);
        robot.pivotElevator.bind(controller.y(), PivotElevator.Goal.L4);
        robot.pivotElevator.bind(controller.dpadUp(), PivotElevator.Goal.BARGE);
        robot.pivotElevator.bind(controller.dpadDown(), PivotElevator.Goal.STOW);
        robot.pivotElevator.bind(controller.dpadLeft(), PivotElevator.Goal.LOWER_ALGAE);
        robot.pivotElevator.bind(controller.dpadRight(), PivotElevator.Goal.UPPER_ALGAE);
        robot.pivotElevator.bind(controller.view(), PivotElevator.Goal.PROCESSOR);
        robot.pivotElevator.bind(controller.rightStick(), PivotElevator.Goal.CORAL_STATION);
        robot.pivotElevator.bind(controller.menu(), PivotElevator.Goal.GROUND_INTAKE);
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
