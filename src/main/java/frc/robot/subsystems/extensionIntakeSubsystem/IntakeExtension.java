package frc.robot.subsystems.extensionIntakeSubsystem;

import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Extension.Geometry.*;
import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Extension.Homing.*;
import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Extension.Motion.*;
import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Extension.SysId.*;
import static org.wpilib.units.Units.*;

import frc.robot.Constants.Mode;
import frc.robot.lib.Mechanism2dCompat;
import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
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
 * Our 2026 intake slid out on a rack and pinion. If we turn the robot on with the intake halfway
 * out, how do we know where zero is? We pull it in until it stalls.
 */
public class IntakeExtension implements Mechanism {
    // GOALS AND STATES

    /** Each goal is how far the slide extends out from the retracted hardstop. */
    public enum Goal {
        STOW(Inches.zero()),
        INTAKE(Inches.of(4.1)),
        /** Half extension to shuffle game pieces toward the indexer. */
        AGITATE(Inches.of(2.05));

        private final Distance extension;

        Goal(Distance extension) {
            this.extension = extension;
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

    private final IntakeExtensionIO io;
    private final IntakeExtensionIOInputsAutoLogged inputs =
            new IntakeExtensionIOInputsAutoLogged();
    private final SysIdRoutine sysIdRoutine;

    private final Alert disconnectedAlert =
            new Alert(
                    "intakeextension-disconnected",
                    "Intake extension motor disconnected.",
                    Alert.Level.HIGH);
    private final Alert jammedAlert =
            new Alert(
                    "intakeextension-jammed",
                    "Intake extension jammed or failed to home. Set a new goal or rehome.",
                    Alert.Level.HIGH);

    private static final Distance VISUAL_BASE_LENGTH = Inches.of(4);
    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Feet.of(4), Feet.of(2.5));
    private final LoggedMechanismLigament2d measuredLigament;
    private final LoggedMechanismLigament2d targetLigament;

    // STATE

    private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
    private final StallDetector homingDetector = new StallDetector(HOMING_CURRENT, HOMING_DEBOUNCE);
    private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
    private final Timer stateTimer = new Timer();

    @AutoLogOutput(key = "IntakeExtension/State")
    private State state = State.DISABLED;

    @AutoLogOutput(key = "IntakeExtension/Goal")
    private Goal goal = Goal.STOW;

    @AutoLogOutput(key = "IntakeExtension/TargetExtension")
    private Distance targetExtension = MIN_EXTENSION;

    private Goal previousGoal = Goal.STOW;

    // After SysId, hold the extension we stopped at until we request another goal.
    private Distance heldExtension = null;

    @AutoLogOutput(key = "IntakeExtension/Homed")
    private boolean homed = false;

    private boolean jammed = false;
    private boolean sysIdActive = false;

    @AutoLogOutput(key = "IntakeExtension/AtGoal")
    private boolean atGoal = false;

    // CONSTRUCTION

    /** In replay, AdvantageKit supplies the sensor readings we recorded on the robot. */
    public static IntakeExtension create(Mode mode) {
        return switch (mode) {
            case REAL -> new IntakeExtension(new IntakeExtensionIOTalonFX());
            case SIM -> new IntakeExtension(new IntakeExtensionIOSim());
            case REPLAY -> new IntakeExtension(new IntakeExtensionIO() {});
        };
    }

    public IntakeExtension(IntakeExtensionIO io) {
        this.io = io;
        sysIdRoutine =
                new SysIdRoutine(
                        "IntakeExtension",
                        this,
                        this::runSysIdVoltage,
                        this::endSysId,
                        this::atSysIdLimit,
                        SYSID_CONFIG);

        var rail = mechanism.getRoot("SlideRail", Inches.of(36), Inches.of(9));
        measuredLigament =
                rail.append(
                        new LoggedMechanismLigament2d(
                                "Measured",
                                VISUAL_BASE_LENGTH,
                                Degrees.zero(),
                                6,
                                new Color8Bit(Color.DARK_ORANGE)));
        measuredLigament.append(
                new LoggedMechanismLigament2d(
                        "IntakeHead",
                        Inches.of(4),
                        Degrees.of(-90),
                        6,
                        new Color8Bit(Color.DARK_ORANGE)));
        targetLigament =
                mechanism
                        .getRoot("SlideTarget", Inches.of(36), Inches.of(10.5))
                        .append(
                                new LoggedMechanismLigament2d(
                                        "Target",
                                        VISUAL_BASE_LENGTH,
                                        Degrees.zero(),
                                        3,
                                        new Color8Bit(Color.DARK_GRAY)));

        stateTimer.start();
        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    // BINDINGS

    /** Press once to move the slide to a position and stay there. */
    public void bind(Trigger button, Goal target) {
        button.onTrue(goTo(target));
    }

    /** Hold the button to extend to this position, then return to the previous goal on release. */
    public void bindWhileHeld(Trigger button, Goal target) {
        button.whileTrue(hold(target));
    }

    // GOALS

    /** A new request lets us retry a move after a jam. */
    public void setGoal(Goal target) {
        if (goal != target || heldExtension != null || jammed) {
            goal = target;
            heldExtension = null;
            jammed = false;
            atGoal = false;
            atGoalDebouncer.calculate(false);

            // Changing goals shouldn't give us more time to find the retracted hardstop.
            if (state == State.MOVING) {
                stateTimer.restart();
            }
        }
    }

    public Goal getGoal() {
        return goal;
    }

    public State getState() {
        return state;
    }

    /** True once the slide has settled at the current goal. */
    public boolean atGoal() {
        return atGoal;
    }

    @AutoLogOutput(key = "IntakeExtension/Extension")
    public Distance getExtension() {
        return Inches.of(inputs.position.in(Inches));
    }

    public SysIdRoutine getSysIdRoutine() {
        return sysIdRoutine;
    }

    // COMMANDS

    /** Wait for the move to finish. Check atGoal() afterward since a fault or jam ends it too. */
    public Command goTo(Goal target) {
        return run(coroutine -> {
                    setGoal(target);
                    coroutine.waitUntil(() -> atGoal() || jammed || state == State.FAULT);
                })
                .named("IntakeExtension GoTo " + target);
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
                .named("IntakeExtension Hold " + target);
    }

    /** Find the retracted hardstop again, then resume the requested goal. */
    public Command rehome() {
        return run(coroutine -> {
                    homed = false;
                    atGoal = false;
                    jammed = false;
                    coroutine.waitUntil(() -> homed || jammed || state == State.FAULT);
                })
                .named("IntakeExtension Rehome");
    }

    public Command sysIdAll() {
        return sysIdRoutine.all();
    }

    // STATE MACHINE

    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("IntakeExtension", inputs);

        updateDetectors();
        targetExtension = calculateTargetExtension();
        var next = nextState(targetExtension);
        if (next != State.MOVING && next != State.AT_GOAL) {
            atGoalDebouncer.calculate(false);
        }
        if (next != state) {
            state = next;
            stateTimer.restart();
        }

        atGoal = state == State.AT_GOAL;
        applyOutput(targetExtension);
        updateTelemetry();
    }

    private void updateDetectors() {
        if (inputs.motorReset) {
            homed = false;
        }
        if (RobotState.isDisabled() || !inputs.connected || inputs.motorReset) {
            homingDetector.reset();
            jamDetector.reset();
            return;
        }

        // We draw high current accelerating too, so we also check how fast the slide is moving.
        var barelyMoving =
                inputs.velocity.abs(InchesPerSecond) < STALL_VELOCITY.in(InchesPerSecond);

        // A stall against the retracted stop zeros the slide. A stall mid-travel is a jam.
        if (state == State.HOMING) {
            if (stateTimer.hasElapsed(HOMING_TIMEOUT)) {
                jammed = true;
            } else if (homingDetector.update(inputs.statorCurrent, barelyMoving)) {
                homed = io.resetPosition(MIN_EXTENSION);
            }
        } else {
            homingDetector.reset();
        }

        if (state == State.MOVING) {
            if (jamDetector.update(inputs.statorCurrent, barelyMoving)
                    || stateTimer.hasElapsed(MOVE_TIMEOUT)) {
                jammed = true;
            }
        } else {
            jamDetector.reset();
        }
    }

    private State nextState(Distance target) {
        if (!inputs.connected) {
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
        if (!homed) {
            return State.HOMING;
        }
        var inTolerance = inputs.position.isNear(target, TOLERANCE);
        return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
    }

    private void applyOutput(Distance target) {
        switch (state) {
            case DISABLED, FAULT, JAMMED -> io.stop();
            case HOMING -> io.setVoltage(HOMING_VOLTAGE, true);
            case MOVING, AT_GOAL -> io.setPosition(target);
            case SYSID -> {
                // The SysId command drives the motor.
            }
        }
    }

    private Distance calculateTargetExtension() {
        var target = heldExtension != null ? heldExtension : goal.extension;
        return Inches.of(
                Math.clamp(target.in(Inches), MIN_EXTENSION.in(Inches), MAX_EXTENSION.in(Inches)));
    }

    // TELEMETRY

    private void updateTelemetry() {
        measuredLigament.setLength(VISUAL_BASE_LENGTH.plus(inputs.position));
        targetLigament.setLength(VISUAL_BASE_LENGTH.plus(targetExtension));
        disconnectedAlert.set(state == State.FAULT);
        jammedAlert.set(state == State.JAMMED);
        Mechanism2dCompat.recordOutput("IntakeExtension/Mechanism2d", mechanism);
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
            heldExtension = inputs.position;
        }
        io.stop();
    }

    private boolean atSysIdLimit(Direction direction) {
        if (!homed || jammed || state == State.FAULT || RobotState.isDisabled()) {
            return true;
        }

        return direction == Direction.FORWARD
                ? inputs.position.gte(MAX_EXTENSION.minus(SYSID_LIMIT_MARGIN))
                : inputs.position.lte(MIN_EXTENSION.plus(SYSID_LIMIT_MARGIN));
    }
}
