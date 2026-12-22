package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.ledsSubsystem.Leds.Pattern;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/** Preview a pattern, then let go to show the highest priority robot status again. */
@Teleop(name = "LEDs Demo", group = "Examples")
public class LedsDemoTeleopOpMode extends PeriodicOpMode {
    public LedsDemoTeleopOpMode(Robot robot) {
        var controller = new CommandXboxController(0);
        robot.leds.bindWhileHeld(controller.a(), Pattern.HAS_GAME_PIECE);
        robot.leds.bindWhileHeld(controller.b(), Pattern.FAULT);
        robot.leds.bindWhileHeld(controller.x(), Pattern.INTAKING);
        robot.leds.bindWhileHeld(controller.y(), Pattern.CLIMBED);
    }
}
