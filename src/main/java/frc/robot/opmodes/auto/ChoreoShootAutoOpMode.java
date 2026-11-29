package frc.robot.opmodes.auto;

import static org.wpilib.units.Units.Seconds;

import frc.robot.Robot;
import frc.robot.auto.ChoreoFollower;
import frc.robot.superstructure.Superstructure.DesiredState;
import java.util.Map;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * Example Choreo autonomous for a shooting game (2026 REBUILT style): resets odometry to the start
 * of {@code ExampleShootAndPickup.traj}, runs the intake via a Choreo event marker while driving,
 * then shoots on arrival using the {@link frc.robot.superstructure.Superstructure}.
 *
 * <p>In WPILib 2027, each autonomous routine is its own {@code @Autonomous} OpMode selected
 * directly from the Driver Station — no {@code SendableChooser} boilerplate needed.
 */
@Autonomous(name = "Choreo: Intake & Shoot", group = "Autonomous")
public class ChoreoShootAutoOpMode extends PeriodicOpMode {
  private final Command routine;

  public ChoreoShootAutoOpMode(Robot robot) {
    routine =
        Command.sequence(
                ChoreoFollower.follow(
                    robot.drive,
                    "ExampleShootAndPickup",
                    Map.of(
                        "intake",
                        () ->
                            robot
                                .superstructure
                                .request(DesiredState.INTAKE)
                                .withTimeout(Seconds.of(1.5))),
                    true,
                    true),
                robot.superstructure.request(DesiredState.SHOOT).withTimeout(Seconds.of(2.5)))
            .named("Choreo Auto: Intake & Shoot");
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
