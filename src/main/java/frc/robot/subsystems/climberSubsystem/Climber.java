package frc.robot.subsystems.climberSubsystem;

import static frc.robot.subsystems.climberSubsystem.ClimberConstants.Geometry.*;
import static frc.robot.subsystems.climberSubsystem.ClimberConstants.Homing.*;
import static frc.robot.subsystems.climberSubsystem.ClimberConstants.Motion.*;
import static frc.robot.subsystems.climberSubsystem.ClimberConstants.Ratchet.*;
import static frc.robot.subsystems.climberSubsystem.ClimberConstants.SysId.*;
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
 * It takes a lot more torque to lift the robot than it does to lift the hooks. We give the Talon a
 * set of gains for each job.
 */
public class Climber implements Mechanism {
    // GOALS AND STATES

    /** Each goal is an extension measured from the retracted hardstop. */
    public enum Goal {
        STOW(MIN_EXTENSION),
        DEPLOY(DEPLOY_EXTENSION),
        CLIMB(CLIMB_EXTENSION);

        private final Distance extension;

        Goal(Distance extension) {
            this.extension = extension;
        }
    }

    public enum State {
        DISABLED,
        FAULT,
        HOMING,
        RELEASING_RATCHET,
        DEPLOYING,
        CLIMBING,
        CLIMBED,
        AT_GOAL,
        JAMMED,
        SYSID
    }

    // HARDWARE AND LOGGING

    private final ClimberIO io;
    private final ClimberIOInputsAutoLogged inputs = new ClimberIOInputsAutoLogged();
    private final SysIdRoutine sysIdRoutine;

    private final Alert disconnectedAlert =
            new Alert("climber-disconnected", "Climber motor disconnected.", Alert.Level.HIGH);
    private final Alert jammedAlert =
            new Alert(
                    "climber-jammed",
                    "Climber jammed or failed to home. Set a new goal or rehome.",
                    Alert.Level.HIGH);

    private static final Distance VISUAL_BASE_HEIGHT = Inches.of(10);
    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Feet.of(3), Feet.of(4));
    private final LoggedMechanismLigament2d targetLigament;
    private final LoggedMechanismLigament2d measuredLigament;

    // STATE

    private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
    private final StallDetector homingDetector = new StallDetector(HOMING_CURRENT, HOMING_DEBOUNCE);
    private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
    private final Timer stateTimer = new Timer();

    @AutoLogOutput(key = "Climber/State")
    private State state = State.DISABLED;

    @AutoLogOutput(key = "Climber/Goal")
    private Goal goal = Goal.STOW;

    @AutoLogOutput(key = "Climber/Setpoint")
    private Distance setpoint = MIN_EXTENSION;

    private Goal previousGoal = Goal.STOW;

    // After SysId, hold the extension we stopped at until we request another goal.
    private Distance heldExtension = null;

    @AutoLogOutput(key = "Climber/Homed")
    private boolean homed = false;

    private boolean jammed = false;
    private boolean sysIdActive = false;

    @AutoLogOutput(key = "Climber/AtGoal")
    private boolean atGoal = false;

    // CONSTRUCTION

    /** In replay, AdvantageKit supplies the sensor readings we recorded on the robot. */
    public static Climber create(Mode mode) {
        return switch (mode) {
            case REAL -> new Climber(new ClimberIOTalonFX());
            case SIM -> new Climber(new ClimberIOSim());
            case REPLAY -> new Climber(new ClimberIO() {});
        };
    }

    public Climber(ClimberIO io) {
        this.io = io;
        sysIdRoutine =
                new SysIdRoutine(
                        "Climber",
                        this,
                        this::runSysIdVoltage,
                        this::endSysId,
                        this::atSysIdLimit,
                        SYSID_CONFIG);

        var root = mechanism.getRoot("Climber", Feet.of(1.5), Inches.of(4));
        root.append(
                new LoggedMechanismLigament2d(
                        "Frame",
                        VISUAL_BASE_HEIGHT.plus(MAX_EXTENSION),
                        Degrees.of(90),
                        6,
                        new Color8Bit(Color.DARK_GRAY)));
        targetLigament =
                root.append(
                        new LoggedMechanismLigament2d(
                                "Target",
                                VISUAL_BASE_HEIGHT,
                                Degrees.of(90),
                                10,
                                new Color8Bit(Color.GOLD)));
        measuredLigament =
                root.append(
                        new LoggedMechanismLigament2d(
                                "Measured",
                                VISUAL_BASE_HEIGHT,
                                Degrees.of(90),
                                6,
                                new Color8Bit(Color.GREEN)));

        stateTimer.start();
        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    // BINDINGS

    /** Press once to move to a climber position and stay there. */
    public void bind(Trigger button, Goal target) {
        button.onTrue(goTo(target));
    }

    /** Hold the button to command this position, then return to the previous goal on release. */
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
            if (state == State.DEPLOYING || state == State.CLIMBING) {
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

    /** True once the winch has settled at STOW, DEPLOY or CLIMB. */
    public boolean atGoal() {
        return atGoal;
    }

    public boolean isClimbed() {
        return state == State.CLIMBED;
    }

    @AutoLogOutput(key = "Climber/Extension")
    public Distance getExtension() {
        return Feet.of(inputs.position.in(Feet));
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
                .named("Climber GoTo " + target);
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
                .named("Climber Hold " + target);
    }

    /** Find the retracted hardstop again, then resume the requested goal. */
    public Command rehome() {
        return run(coroutine -> {
                    homed = false;
                    atGoal = false;
                    jammed = false;
                    coroutine.waitUntil(() -> homed || jammed || state == State.FAULT);
                })
                .named("Climber Rehome");
    }

    // STATE MACHINE

    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Climber", inputs);

        updateDetectors();
        setpoint = calculateTargetExtension();
        var next = nextState(setpoint);
        if (next != State.DEPLOYING
                && next != State.CLIMBING
                && next != State.AT_GOAL
                && next != State.CLIMBED) {
            atGoalDebouncer.calculate(false);
        }
        if (next != state) {
            state = next;
            stateTimer.restart();
        }

        atGoal = state == State.AT_GOAL || state == State.CLIMBED;
        applyOutput(setpoint);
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

        // We draw high current getting moving too, so we also check how fast the winch is turning.
        var barelyMoving = inputs.velocity.abs(FeetPerSecond) < STALL_VELOCITY.in(FeetPerSecond);

        if (state == State.HOMING) {
            if (stateTimer.hasElapsed(HOMING_TIMEOUT)) {
                jammed = true;
            } else if (homingDetector.update(inputs.statorCurrent, barelyMoving)) {
                homed = io.resetPosition(MIN_EXTENSION);
            }
        } else {
            homingDetector.reset();
        }

        if (state == State.DEPLOYING || state == State.CLIMBING) {
            if (jamDetector.update(inputs.statorCurrent, barelyMoving)
                    || stateTimer.hasElapsed(MOVE_TIMEOUT)) {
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
        if (!homed) {
            return State.HOMING;
        }

        var inTolerance = inputs.position.isNear(target, TOLERANCE);
        var settled = atGoalDebouncer.calculate(inTolerance);

        if (goal == Goal.CLIMB && heldExtension == null) {
            if (settled || state == State.CLIMBED) {
                return State.CLIMBED;
            }
            return State.CLIMBING;
        }

        if (settled) {
            return State.AT_GOAL;
        }

        // Extending upward requires opening the ratchet pawl before we apply upward torque.
        var movingUp = target.in(Feet) > inputs.position.in(Feet);
        if (HAS_RATCHET_SERVO && movingUp) {
            if (inputs.ratchetEngaged
                    || (state == State.RELEASING_RATCHET
                            && !stateTimer.hasElapsed(RATCHET_RELEASE_TIME))) {
                return State.RELEASING_RATCHET;
            }
        }

        return State.DEPLOYING;
    }

    private void applyOutput(Distance target) {
        switch (state) {
            case DISABLED, FAULT, JAMMED -> {
                io.setRatchetEngaged(true);
                io.stop();
            }
            case HOMING -> {
                io.setRatchetEngaged(false);
                io.setVoltage(HOMING_VOLTAGE, true);
            }
            case RELEASING_RATCHET -> {
                io.setRatchetEngaged(false);
                io.stop();
            }
            case DEPLOYING -> {
                io.setRatchetEngaged(false);
                io.setPosition(target, 0);
            }
            case CLIMBING -> {
                io.setRatchetEngaged(true);
                io.setPosition(target, 1);
            }
            case CLIMBED -> {
                // Ratchet and brake mode hold the robot safely without heating the motors.
                io.setRatchetEngaged(true);
                io.stop();
            }
            case AT_GOAL -> {
                io.setRatchetEngaged(goal == Goal.STOW && heldExtension == null);
                io.setPosition(target, 0);
            }
            case SYSID -> {
                io.setRatchetEngaged(false);
            }
        }
    }

    private Distance calculateTargetExtension() {
        var target = heldExtension != null ? heldExtension : goal.extension;
        return Feet.of(Math.clamp(target.in(Feet), MIN_EXTENSION.in(Feet), MAX_EXTENSION.in(Feet)));
    }

    // TELEMETRY

    private void updateTelemetry() {
        targetLigament.setLength(VISUAL_BASE_HEIGHT.plus(setpoint));
        measuredLigament.setLength(VISUAL_BASE_HEIGHT.plus(inputs.position));
        disconnectedAlert.set(state == State.FAULT);
        jammedAlert.set(state == State.JAMMED);
        Mechanism2dCompat.recordOutput("Climber/Mechanism2d", mechanism);
    }

    // SYSID

    private void runSysIdVoltage(Voltage v) {
        if (state == State.FAULT || RobotState.isDisabled()) {
            io.stop();
            return;
        }
        sysIdActive = true;
        io.setRatchetEngaged(false);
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
