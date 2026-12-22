package frc.robot.opmodes.auto;

import static org.wpilib.units.Units.Seconds;

import frc.robot.Robot;
import frc.robot.auto.ChoreoFollower;
import frc.robot.superstructure.Superstructure.DesiredState;
import java.util.Map;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * Start the intake when we reach the marker in Choreo. Once we finish driving, ask the
 * superstructure to shoot.
 */
@Autonomous(name = "Choreo: Intake & Shoot", group = "Autonomous")
public class ChoreoShootAutoOpMode extends PeriodicOpMode {
    private final Command routine;

    public ChoreoShootAutoOpMode(Robot robot) {
        Supplier<Command> intake =
                () ->
                        robot.superstructure
                                .request(DesiredState.INTAKE)
                                .withTimeout(Seconds.of(1.5));
        var path =
                ChoreoFollower.follow(
                        robot.drive, "ExampleShootAndPickup", Map.of("intake", intake), true, true);
        var shoot = robot.superstructure.request(DesiredState.SHOOT).withTimeout(Seconds.of(2.5));
        routine = Command.sequence(path, shoot).named("Choreo Auto: Intake & Shoot");
    }

    @Override
    public void start() {
        Scheduler.getDefault().schedule(routine);
    }

    @Override
    public void end() {
        Scheduler.getDefault().cancel(routine);
    }
}
