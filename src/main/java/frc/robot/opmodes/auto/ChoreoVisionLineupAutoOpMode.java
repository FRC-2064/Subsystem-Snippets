package frc.robot.opmodes.auto;

import static frc.robot.auto.AutoConstants.EXAMPLE_LINEUP_TAG_ID;
import static org.wpilib.units.Units.Seconds;

import frc.robot.Robot;
import frc.robot.auto.ChoreoFollower;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.pivotelevator.PivotElevator;
import frc.robot.subsystems.vision.VisionConstants;
import java.util.Map;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * Example Choreo + Vision handoff autonomous for a pick-and-place game (2025 Reefscape style):
 * follows a Choreo path quickly, hands off seamlessly to {@code VisionCommands.alignToTagPose} for
 * sub-inch reef branch alignment while raising the elevator to L4, holds briefly to score, then
 * stows.
 */
@Autonomous(name = "Choreo + Vision Lineup", group = "Autonomous")
public class ChoreoVisionLineupAutoOpMode extends PeriodicOpMode {
  private final Command routine;

  public ChoreoVisionLineupAutoOpMode(Robot robot) {
    routine =
        Command.sequence(
                Command.parallel(
                        ChoreoFollower.followThenAlignToTag(
                            robot.drive,
                            "ExampleShootAndPickup",
                            EXAMPLE_LINEUP_TAG_ID,
                            VisionConstants.REEF_LEFT_BRANCH,
                            Map.of(),
                            true),
                        Command.sequence(
                                robot.elevator.goTo(Elevator.Goal.L4),
                                robot.pivotElevator.goTo(PivotElevator.Goal.L4))
                            .named("Raise To L4"))
                    .named("Drive, Vision Align, Raise"),
                Command.waitFor(Seconds.of(0.4)).named("Score Pause"),
                Command.parallel(
                        robot.elevator.goTo(Elevator.Goal.STOW),
                        robot.pivotElevator.goTo(PivotElevator.Goal.STOW))
                    .named("Stow After Score"))
            .named("Choreo + Vision Auto: Score L4");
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
