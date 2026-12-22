package frc.robot.lib;

import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.function.Consumer;
import java.util.function.DoubleFunction;
import java.util.function.Predicate;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.RobotState;
import org.wpilib.sysid.SysIdRoutineLog;
import org.wpilib.system.Timer;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Velocity;
import org.wpilib.units.measure.Voltage;

/**
 * We log which SysId test is running alongside the voltage, position and velocity from the IO. Each
 * mechanism decides when it has run out of room to keep moving.
 */
public final class SysIdRoutine {
    /** Test direction. Forward is positive voltage. */
    public enum Direction {
        FORWARD,
        REVERSE
    }

    /**
     * @param rampRate quasistatic voltage ramp rate
     * @param stepVoltage dynamic test step voltage
     * @param timeout longest a single test may run
     */
    public record Config(Velocity<VoltageUnit> rampRate, Voltage stepVoltage, Time timeout) {}

    private static final Time PAUSE_BETWEEN_TESTS = Seconds.of(1.0);

    private final String name;
    private final Mechanism mechanism;
    private final Consumer<Voltage> drive;
    private final Runnable stop;
    private final Predicate<Direction> atLimit;
    private final Config config;
    private final Consumer<String> stateLogger;

    /**
     * @param name log prefix, normally the mechanism name
     * @param mechanism mechanism the tests require
     * @param drive applies a test voltage; the mechanism treats the first call as the test starting
     * @param stop called once when a test ends for any reason
     * @param atLimit true when the mechanism must not travel further in a direction; a test in that
     *     direction ends (or never starts)
     */
    public SysIdRoutine(
            String name,
            Mechanism mechanism,
            Consumer<Voltage> drive,
            Runnable stop,
            Predicate<Direction> atLimit,
            Config config) {
        this(name, mechanism, drive, stop, atLimit, config, state -> {});
    }

    /**
     * Same as the six-argument constructor, plus a logger that receives every test state string
     * (for example {@code "quasistatic-forward"}).
     */
    public SysIdRoutine(
            String name,
            Mechanism mechanism,
            Consumer<Voltage> drive,
            Runnable stop,
            Predicate<Direction> atLimit,
            Config config,
            Consumer<String> stateLogger) {
        this.name = name;
        this.mechanism = mechanism;
        this.drive = drive;
        this.stop = stop;
        this.atLimit = atLimit;
        this.config = config;
        this.stateLogger = stateLogger;
    }

    /** Hold a button for one test. A and B ramp the voltage up. X and Y apply it all at once. */
    public void bind(CommandXboxController controller) {
        controller.a().whileTrue(quasistatic(Direction.FORWARD));
        controller.b().whileTrue(quasistatic(Direction.REVERSE));
        controller.x().whileTrue(dynamic(Direction.FORWARD));
        controller.y().whileTrue(dynamic(Direction.REVERSE));
        controller.rightBumper().onTrue(all());
    }

    /** Voltage ramps up at the configured rate. */
    public Command quasistatic(Direction direction) {
        var sign = direction == Direction.FORWARD ? 1.0 : -1.0;
        var voltsPerSecond = config.rampRate().baseUnitMagnitude();
        return test(
                direction == Direction.FORWARD
                        ? SysIdRoutineLog.State.QUASISTATIC_FORWARD
                        : SysIdRoutineLog.State.QUASISTATIC_REVERSE,
                direction,
                seconds -> Volts.of(sign * voltsPerSecond * seconds));
    }

    /** Voltage steps straight to the configured step voltage. */
    public Command dynamic(Direction direction) {
        var sign = direction == Direction.FORWARD ? 1.0 : -1.0;
        var step = Volts.of(sign * config.stepVoltage().in(Volts));
        return test(
                direction == Direction.FORWARD
                        ? SysIdRoutineLog.State.DYNAMIC_FORWARD
                        : SysIdRoutineLog.State.DYNAMIC_REVERSE,
                direction,
                seconds -> step);
    }

    /**
     * All four tests back to back. Directions alternate so positional mechanisms reposition
     * themselves between tests; between tests the mechanism holds where the last test stopped.
     */
    public Command all() {
        return Command.sequence(
                        quasistatic(Direction.FORWARD),
                        pause(),
                        quasistatic(Direction.REVERSE),
                        pause(),
                        dynamic(Direction.FORWARD),
                        pause(),
                        dynamic(Direction.REVERSE))
                .named(name + " SysId All");
    }

    private Command pause() {
        return Command.waitFor(PAUSE_BETWEEN_TESTS).named(name + " SysId Pause");
    }

    private Command test(
            SysIdRoutineLog.State state,
            Direction direction,
            DoubleFunction<Voltage> voltageAtTime) {
        return mechanism
                .run(
                        coroutine -> {
                            var timer = new Timer();
                            timer.start();
                            while (!RobotState.isDisabled()
                                    && !timer.hasElapsed(config.timeout())
                                    && !atLimit.test(direction)) {
                                drive.accept(voltageAtTime.apply(timer.get()));
                                Logger.recordOutput(name + "/SysIdState", state.toString());
                                stateLogger.accept(state.toString());
                                coroutine.yield();
                            }
                        })
                .whenExited(
                        () -> {
                            stop.run();
                            Logger.recordOutput(
                                    name + "/SysIdState", SysIdRoutineLog.State.NONE.toString());
                            stateLogger.accept(SysIdRoutineLog.State.NONE.toString());
                        })
                .named(name + " SysId " + state);
    }
}
