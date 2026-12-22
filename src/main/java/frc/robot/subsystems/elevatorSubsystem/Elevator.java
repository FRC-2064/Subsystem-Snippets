package frc.robot.subsystems.elevatorSubsystem;

import static frc.robot.subsystems.elevatorSubsystem.ElevatorConstants.Geometry.*;
import static frc.robot.subsystems.elevatorSubsystem.ElevatorConstants.Homing.*;
import static frc.robot.subsystems.elevatorSubsystem.ElevatorConstants.Motion.*;
import static frc.robot.subsystems.elevatorSubsystem.ElevatorConstants.SysId.*;
import static org.wpilib.units.Units.*;

import frc.robot.Constants.Mode;
import frc.robot.lib.Mechanism2dCompat;
import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * In 2025 we used a pivot arm to score on L1 through L3. What if we had built a belt-driven
 * elevator to reach L4?
 */
public class Elevator implements Mechanism {
    // GOALS AND STATES

    /** Each level is a height measured from the bottom of the elevator. */
    public enum Goal {
        STOW(Feet.zero()),
        CORAL_STATION(Inches.of(3.0)),
        PROCESSOR(Inches.of(2.0)),
        L1(Inches.of(10.0)),
        L2(Feet.of(1.5)),
        L3(Inches.of(34.0)),
        L4(Feet.of(5)),
        LOWER_ALGAE(Inches.of(26.0)),
        UPPER_ALGAE(Feet.of(3.5)),
        BARGE(Inches.of(70.0)),
        TRACKING(null);

        private final Distance height;

        Goal(Distance height) {
            this.height = height;
        }
    }

    public enum State {
        DISABLED,
        FAULT,
        HOMING,
        MOVING,
        AT_GOAL,
        JAMMED,
        SYSID
    }

    // HARDWARE AND LOGGING

    private final ElevatorIO io;
    private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
    private final SysIdRoutine sysIdRoutine;

    private final Alert disconnectedAlert =
            new Alert("elevator-disconnected", "Elevator motor disconnected.", Alert.Level.HIGH);
    private final Alert jammedAlert =
            new Alert(
                    "elevator-jammed",
                    "Elevator jammed or failed to home. Set a new goal or rehome.",
                    Alert.Level.HIGH);

    private static final Distance VISUAL_BASE_HEIGHT = Inches.of(14);
    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Feet.of(3), Feet.of(8));
    private final LoggedMechanismLigament2d measuredLigament =
            addCarriage("Mast", "Carriage", Feet.of(1.5), 6, Color.CYAN);
    private final LoggedMechanismLigament2d targetLigament =
            addCarriage("Target", "TargetHeight", Feet.of(1.625), 3, Color.DARK_GRAY);

    // STATE

    private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
    private final StallDetector homingDetector = new StallDetector(HOMING_CURRENT, HOMING_DEBOUNCE);
    private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
    private final Timer stateTimer = new Timer();

    @AutoLogOutput(key = "Elevator/State")
    private State state = State.DISABLED;

    @AutoLogOutput(key = "Elevator/Goal")
    private Goal goal = Goal.STOW;

    @AutoLogOutput(key = "Elevator/TargetHeight")
    private Distance targetHeight = MIN_HEIGHT;

    private Goal previousGoal = Goal.STOW;
    private Supplier<Distance> trackingSupplier = () -> MIN_HEIGHT;

    // After SysId, hold the height we stopped at until we request another goal.
    private Distance heldHeight = null;

    @AutoLogOutput(key = "Elevator/Homed")
    private boolean homed = false;

    private boolean jammed = false;
    private boolean sysIdActive = false;

    @AutoLogOutput(key = "Elevator/AtGoal")
    private boolean atGoal = false;

    // CONSTRUCTION

    /** In replay, AdvantageKit supplies the sensor readings we recorded on the robot. */
    public static Elevator create(Mode mode) {
        return switch (mode) {
            case REAL -> new Elevator(new ElevatorIOTalonFX());
            case SIM -> new Elevator(new ElevatorIOSim());
            case REPLAY -> new Elevator(new ElevatorIO() {});
        };
    }

    public Elevator(ElevatorIO io) {
        this.io = io;
        sysIdRoutine =
                new SysIdRoutine(
                        "Elevator",
                        this,
                        this::runSysIdVoltage,
                        this::endSysId,
                        this::atSysIdLimit,
                        SYSID_CONFIG);

        mechanism
                .getRoot("Mast", Feet.of(1.5), Inches.of(6))
                .append(
                        new LoggedMechanismLigament2d(
                                "OuterStage",
                                Feet.of(3),
                                Degrees.of(90),
                                8,
                                new Color8Bit(Color.DARK_GRAY)));

        stateTimer.start();
        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    // BINDINGS

    /** Press once to go to a height and stay there. */
    public void bind(Trigger button, Goal target) {
        button.onTrue(goTo(target));
    }

    /** Let go of the button to go back to the previous goal. */
    public void bindWhileHeld(Trigger button, Goal target) {
        button.whileTrue(hold(target));
    }

    // GOALS

    /** A new request lets us retry a move after a jam. */
    public void setGoal(Goal target) {
        if (goal != target || heldHeight != null || jammed) {
            goal = target;
            heldHeight = null;
            jammed = false;
            atGoal = false;
            atGoalDebouncer.calculate(false);

            // Changing scoring levels shouldn't give us more time to find the bottom.
            if (state == State.MOVING) {
                stateTimer.restart();
            }
        }
    }

    /** Use TRACKING when the height we want can change while we're moving. */
    public void setTrackingSupplier(Supplier<Distance> supplier) {
        trackingSupplier = supplier;
    }

    public Goal getGoal() {
        return goal;
    }

    public State getState() {
        return state;
    }

    /** True once the elevator has settled at the current goal. */
    public boolean atGoal() {
        return atGoal;
    }

    @AutoLogOutput(key = "Elevator/Height")
    public Distance getHeight() {
        return Feet.of(inputs.position.in(Feet));
    }

    public SysIdRoutine getSysIdRoutine() {
        return sysIdRoutine;
    }

    // COMMANDS

    /** Wait for the move to finish. Check atGoal() before scoring since a fault ends it too. */
    public Command goTo(Goal target) {
        return run(coroutine -> {
                    setGoal(target);
                    coroutine.waitUntil(() -> atGoal() || jammed || state == State.FAULT);
                })
                .named("Elevator GoTo " + target);
    }

    /** Release to return to the previous goal. A jam still needs a new request. */
    public Command hold(Goal target) {
        return run(coroutine -> {
                    previousGoal = goal;
                    setGoal(target);
                    coroutine.park();
                })
                .whenExited(
                        () -> {
                            if (!jammed) {
                                setGoal(previousGoal);
                            }
                        })
                .named("Elevator Hold " + target);
    }

    /** Find the bottom again, then resume the requested goal. */
    public Command rehome() {
        return run(coroutine -> {
                    homed = false;
                    atGoal = false;
                    jammed = false;
                    coroutine.waitUntil(() -> homed || jammed || state == State.FAULT);
                })
                .named("Elevator Rehome");
    }

    // STATE MACHINE

    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Elevator", inputs);

        updateDetectors();
        targetHeight = calculateTargetHeight();
        var next = nextState(targetHeight);
        if (next != State.MOVING && next != State.AT_GOAL) {
            atGoalDebouncer.calculate(false);
        }
        if (next != state) {
            state = next;
            stateTimer.restart();
        }

        atGoal = state == State.AT_GOAL;
        applyOutput(targetHeight);
        updateTelemetry();
    }

    private void updateDetectors() {
        if (inputs.leaderReset) {
            homed = false;
        }
        if (RobotState.isDisabled()
                || !inputs.leaderConnected
                || !inputs.followerConnected
                || inputs.leaderReset) {
            homingDetector.reset();
            jamDetector.reset();
            return;
        }

        // We draw a lot of current accelerating too, so we also check how fast we're moving.
        var barelyMoving = inputs.velocity.abs(FeetPerSecond) < STALL_VELOCITY.in(FeetPerSecond);

        // A stall at the bottom is how we zero the elevator. On the way to L4 it's a jam.
        if (state == State.HOMING) {
            if (stateTimer.hasElapsed(HOMING_TIMEOUT)) {
                jammed = true;
            } else if (homingDetector.update(inputs.statorCurrent, barelyMoving)) {
                homed = io.resetPosition(MIN_HEIGHT);
            }
        } else {
            homingDetector.reset();
        }

        if (state == State.MOVING) {
            var stalled = jamDetector.update(inputs.statorCurrent, barelyMoving);
            var timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
            if (stalled || timedOut) {
                jammed = true;
            }
        } else {
            jamDetector.reset();
        }
    }

    private State nextState(Distance target) {
        if (!inputs.leaderConnected || !inputs.followerConnected) {
            return State.FAULT;
        }
        if (RobotState.isDisabled()) {
            return State.DISABLED;
        }
        if (sysIdActive) {
            return State.SYSID;
        }
        if (jammed) {
            return State.JAMMED;
        }
        // We can ask for L4 as soon as we enable. We still have to find the bottom first.
        if (!homed) {
            return State.HOMING;
        }
        // We can pass through the right height on our way to overshooting it.
        var inTolerance = inputs.position.isNear(target, TOLERANCE);
        return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
    }

    private void applyOutput(Distance target) {
        switch (state) {
            case DISABLED, FAULT, JAMMED -> io.stop();
            case HOMING -> io.setVoltage(HOMING_VOLTAGE, true);
            case MOVING, AT_GOAL -> io.setPosition(target);
            case SYSID -> {
                // The SysId command drives the motors.
            }
        }
    }

    private Distance calculateTargetHeight() {
        Distance target;
        if (heldHeight != null) {
            target = heldHeight;
        } else if (goal == Goal.TRACKING) {
            target = trackingSupplier.get();
        } else {
            target = goal.height;
        }
        return Feet.of(Math.clamp(target.in(Feet), MIN_HEIGHT.in(Feet), MAX_HEIGHT.in(Feet)));
    }

    // TELEMETRY

    // In AdvantageScope, compare the carriage in cyan to the height we asked for in gray.
    private LoggedMechanismLigament2d addCarriage(
            String root, String name, Distance x, double width, Color color) {
        return mechanism
                .getRoot(root, x, Inches.of(6))
                .append(
                        new LoggedMechanismLigament2d(
                                name,
                                VISUAL_BASE_HEIGHT,
                                Degrees.of(90),
                                width,
                                new Color8Bit(color)));
    }

    private void updateTelemetry() {
        measuredLigament.setLength(VISUAL_BASE_HEIGHT.plus(inputs.position));
        targetLigament.setLength(VISUAL_BASE_HEIGHT.plus(targetHeight));
        disconnectedAlert.set(state == State.FAULT);
        jammedAlert.set(state == State.JAMMED);
        Mechanism2dCompat.recordOutput("Elevator/Mechanism2d", mechanism);
    }

    // SYSID

    private void runSysIdVoltage(Voltage v) {
        if (state == State.FAULT || RobotState.isDisabled()) {
            io.stop();
            return;
        }
        sysIdActive = true;
        io.setVoltage(v, false);
    }

    private void endSysId() {
        if (sysIdActive) {
            sysIdActive = false;
            heldHeight = inputs.position;
        }
        io.stop();
    }

    private boolean atSysIdLimit(Direction direction) {
        if (!homed || jammed || state == State.FAULT || RobotState.isDisabled()) {
            return true;
        }

        return direction == Direction.FORWARD
                ? inputs.position.gte(MAX_HEIGHT.minus(SYSID_LIMIT_MARGIN))
                : inputs.position.lte(MIN_HEIGHT.plus(SYSID_LIMIT_MARGIN));
    }
}
