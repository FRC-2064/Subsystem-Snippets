package frc.robot.opmodes.auto;

import static frc.robot.auto.AutoConstants.Lineup.*;
import static frc.robot.subsystems.visionSubsystem.VisionConstants.Offsets.REEF_LEFT_BRANCH;
import static org.wpilib.units.Units.Seconds;

import frc.robot.Robot;
import frc.robot.auto.ChoreoFollower;
import frc.robot.subsystems.elevatorSubsystem.Elevator;
import frc.robot.subsystems.pivotElevatorSubsystem.PivotElevator;
import frc.robot.subsystems.visionSubsystem.VisionCommands;
import java.util.Map;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * Drive to the scoring area and raise the elevators. The tag gives us a reference for the final
 * lineup.
 */
@Autonomous(name = "Choreo + Vision Lineup", group = "Autonomous")
public class ChoreoVisionLineupAutoOpMode extends PeriodicOpMode {
    private final Command routine;

    public ChoreoVisionLineupAutoOpMode(Robot robot) {
        var path =
                ChoreoFollower.follow(robot.drive, "ExampleShootAndPickup", Map.of(), true, false);
        // If we can't settle, we still want to bring the elevators back down.
        var lineup =
                VisionCommands.alignToNearestTag(
                                robot.drive, robot.vision, REEF_LEFT_BRANCH, BLUE_TAG, RED_TAG)
                        .withTimeout(LINEUP_TIMEOUT);
        var drive = Command.sequence(path, lineup).named("Drive to tag");
        var raise =
                Command.sequence(
                                robot.elevator.goTo(Elevator.Goal.L4),
                                robot.pivotElevator.goTo(PivotElevator.Goal.L4))
                        .named("Raise To L4");
        var stow =
                Command.parallel(
                                robot.elevator.goTo(Elevator.Goal.STOW),
                                robot.pivotElevator.goTo(PivotElevator.Goal.STOW))
                        .named("Stow After Score");

        routine =
                Command.sequence(
                                Command.parallel(drive, raise).named("Drive, Vision Align, Raise"),
                                Command.waitFor(Seconds.of(0.4)).named("Score Pause"),
                                stow)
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
