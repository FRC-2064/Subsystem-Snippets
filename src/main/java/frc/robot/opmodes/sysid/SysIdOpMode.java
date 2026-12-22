package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

/**
 * To characterize a different mechanism, change the name above the class and the routine below. If
 * it needs to home, wait for it to finish before starting a test.
 */
@Utility(name = "SysId: Elevator", group = "Examples")
public class SysIdOpMode extends PeriodicOpMode {
    public SysIdOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        var routine = robot.elevator.getSysIdRoutine();

        routine.bind(controller);
    }
}
