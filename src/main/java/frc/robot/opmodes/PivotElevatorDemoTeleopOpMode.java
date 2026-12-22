package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.pivotElevatorSubsystem.PivotElevator.Goal;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Go from ground intake to L4. Watch when the telescope retracts and when it starts extending
 * again.
 */
@Teleop(name = "Pivot Elevator Demo", group = "Examples")
public class PivotElevatorDemoTeleopOpMode extends PeriodicOpMode {
    public PivotElevatorDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        var elevator = robot.pivotElevator;
        elevator.bind(controller.a(), Goal.L1);
        elevator.bind(controller.b(), Goal.L2);
        elevator.bind(controller.x(), Goal.L3);
        elevator.bind(controller.y(), Goal.L4);
        elevator.bind(controller.dpadDown(), Goal.STOW);
        elevator.bind(controller.menu(), Goal.GROUND_INTAKE);
        elevator.bindWhileHeld(controller.rightBumper(), Goal.CORAL_STATION);
    }
}
