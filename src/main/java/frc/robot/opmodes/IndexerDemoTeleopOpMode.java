package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.indexerSubsystem.Indexer.Goal;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/** Let go of feed and watch how long the kicker runs after the spindexer stops. */
@Teleop(name = "Indexer Demo", group = "Examples")
public class IndexerDemoTeleopOpMode extends PeriodicOpMode {
    public IndexerDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        robot.indexer.bindWhileHeld(controller.rightBumper(), Goal.FEED);
        robot.indexer.bindWhileHeld(controller.leftBumper(), Goal.EJECT);
    }
}
