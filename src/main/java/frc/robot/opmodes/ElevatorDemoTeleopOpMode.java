package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.elevatorSubsystem.Elevator.Goal;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/** Try holding the right bumper after selecting a level. Let go and watch where we end up. */
@Teleop(name = "Elevator Demo", group = "Examples")
public class ElevatorDemoTeleopOpMode extends PeriodicOpMode {
    public ElevatorDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        var elevator = robot.elevator;

        elevator.bind(controller.a(), Goal.L1);
        elevator.bind(controller.b(), Goal.L2);
        elevator.bind(controller.x(), Goal.L3);
        elevator.bind(controller.y(), Goal.L4);
        elevator.bind(controller.dpadDown(), Goal.STOW);

        elevator.bindWhileHeld(controller.rightBumper(), Goal.CORAL_STATION);
    }
}
