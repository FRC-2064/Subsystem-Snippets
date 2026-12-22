package frc.robot.opmodes;

import static org.wpilib.units.Units.Seconds;

import frc.robot.Robot;
import frc.robot.superstructure.Superstructure.DesiredState;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/** Try the same intake and shoot requests we use in teleop, this time on a timer. */
@Autonomous(name = "Default Auto", group = "Autonomous")
public class DefaultAutoOpMode extends PeriodicOpMode {
    private final Command routine;

    public DefaultAutoOpMode(Robot robot) {
        routine =
                Command.sequence(
                                robot.superstructure
                                        .request(DesiredState.INTAKE)
                                        .withTimeout(Seconds.of(2.0)),
                                robot.superstructure
                                        .request(DesiredState.SHOOT)
                                        .withTimeout(Seconds.of(3.0)))
                        .named("Example Auto: Intake Then Shoot");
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
