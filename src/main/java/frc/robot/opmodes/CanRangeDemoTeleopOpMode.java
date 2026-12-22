package frc.robot.opmodes;

import frc.robot.Robot;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Hold A in sim to put a piece in the chute. Compare the detection bit with the reading after
 * debounce.
 */
@Teleop(name = "CANrange Demo", group = "Examples")
public class CanRangeDemoTeleopOpMode extends PeriodicOpMode {
    public CanRangeDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        robot.canRange.bindSimulatedPiece(controller.a());
    }
}
