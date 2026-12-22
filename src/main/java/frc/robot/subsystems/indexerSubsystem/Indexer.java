package frc.robot.subsystems.indexerSubsystem;

import static frc.robot.subsystems.indexerSubsystem.IndexerConstants.Operation.*;
import static frc.robot.subsystems.indexerSubsystem.IndexerConstants.SysId.*;
import static org.wpilib.units.Units.*;

import frc.robot.Constants.Mode;
import frc.robot.lib.Mechanism2dCompat;
import frc.robot.lib.SysIdRoutine;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * The spindexer brings the balls around to the kicker. When we stop shooting, we back the kicker up
 * a little so we don't leave a ball against the flywheel.
 */
public class Indexer implements Mechanism {
    // GOALS AND STATES

    public enum Goal {
        IDLE,
        FEED,
        EJECT
    }

    public enum State {
        DISABLED,
        FAULT,
        IDLE,
        FEEDING,
        CLEARING,
        EJECTING,
        SYSID
    }

    private enum Motor {
        SPINDEXER,
        KICKER
    }

    // HARDWARE AND LOGGING

    private final IndexerIO io;
    private final IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();
    private final SysIdRoutine spindexerSysId;
    private final SysIdRoutine kickerSysId;
    private final Alert disconnectedAlert =
            new Alert("indexer-disconnected", "Indexer motor disconnected.", Alert.Level.HIGH);

    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Inches.of(40), Inches.of(32));
    private final LoggedMechanismLigament2d[] spindexerSpokes = new LoggedMechanismLigament2d[4];
    private final LoggedMechanismLigament2d[] kickerSpokes = new LoggedMechanismLigament2d[4];

    // STATE

    private final Timer stateTimer = new Timer();

    @AutoLogOutput(key = "Indexer/State")
    private State state = State.DISABLED;

    @AutoLogOutput(key = "Indexer/Goal")
    private Goal goal = Goal.IDLE;

    private Motor sysIdMotor = null;

    // CONSTRUCTION

    /** In replay, AdvantageKit supplies the sensor readings we recorded on the robot. */
    public static Indexer create(Mode mode) {
        return switch (mode) {
            case REAL -> new Indexer(new IndexerIOTalonFX());
            case SIM -> new Indexer(new IndexerIOSim());
            case REPLAY -> new Indexer(new IndexerIO() {});
        };
    }

    public Indexer(IndexerIO io) {
        this.io = io;
        spindexerSysId =
                new SysIdRoutine(
                        "Indexer/Spindexer",
                        this,
                        voltage -> runSysIdVoltage(Motor.SPINDEXER, voltage),
                        this::endSysId,
                        direction -> state == State.FAULT || RobotState.isDisabled(),
                        SYSID_CONFIG);
        kickerSysId =
                new SysIdRoutine(
                        "Indexer/Kicker",
                        this,
                        voltage -> runSysIdVoltage(Motor.KICKER, voltage),
                        this::endSysId,
                        direction -> state == State.FAULT || RobotState.isDisabled(),
                        SYSID_CONFIG);

        var spindexerRoot = mechanism.getRoot("Spindexer", Inches.of(22), Inches.of(10));
        var kickerRoot = mechanism.getRoot("Kicker", Inches.of(14), Inches.of(14));
        for (int i = 0; i < 4; i++) {
            spindexerSpokes[i] =
                    spindexerRoot.append(
                            new LoggedMechanismLigament2d(
                                    "SpindexerSpoke" + i,
                                    Inches.of(4),
                                    Degrees.of(90.0 * i),
                                    4.0,
                                    new Color8Bit(Color.DARK_GRAY)));
            kickerSpokes[i] =
                    kickerRoot.append(
                            new LoggedMechanismLigament2d(
                                    "KickerSpoke" + i,
                                    Inches.of(2.5),
                                    Degrees.of(90.0 * i),
                                    4.0,
                                    new Color8Bit(Color.DARK_GRAY)));
        }

        stateTimer.start();
        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    // BINDINGS

    /** Press once to switch to this goal and stay there until another goal is requested. */
    public void bind(Trigger button, Goal target) {
        button.onTrue(run(coroutine -> setGoal(target)).named("Indexer " + target));
    }

    /** Let go of the button to return to IDLE (and clear the kicker if we were feeding). */
    public void bindWhileHeld(Trigger button, Goal target) {
        button.whileTrue(hold(target));
    }

    // GOALS

    public void setGoal(Goal newGoal) {
        goal = newGoal;
    }

    public Goal getGoal() {
        return goal;
    }

    public State getState() {
        return state;
    }

    public boolean isFeeding() {
        return state == State.FEEDING;
    }

    public SysIdRoutine getSpindexerSysIdRoutine() {
        return spindexerSysId;
    }

    public SysIdRoutine getKickerSysIdRoutine() {
        return kickerSysId;
    }

    // COMMANDS

    /** Holds a goal while the command runs, then idles (clearing the kicker after a feed). */
    public Command hold(Goal target) {
        return run(coroutine -> {
                    setGoal(target);
                    coroutine.park();
                })
                .whenExited(() -> setGoal(Goal.IDLE))
                .named("Indexer Hold " + target);
    }

    // STATE MACHINE

    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Indexer", inputs);

        var next = nextState();
        if (next != state) {
            state = next;
            stateTimer.restart();
        }
        applyOutput();
        updateTelemetry();
    }

    private State nextState() {
        if (!inputs.spindexerConnected
                || !inputs.kickerLeaderConnected
                || !inputs.kickerFollowerConnected) {
            return State.FAULT;
        }
        if (RobotState.isDisabled()) {
            return State.DISABLED;
        }
        if (sysIdMotor != null) {
            return State.SYSID;
        }
        return switch (goal) {
            case FEED -> State.FEEDING;
            case EJECT -> State.EJECTING;
            case IDLE -> {
                // Reverse the kicker briefly after feeding so a game piece is not left touching the
                // flywheel while it spins down or changes speed.
                var justFed = state == State.FEEDING;
                var stillClearing = state == State.CLEARING && !stateTimer.hasElapsed(CLEAR_TIME);
                yield justFed || stillClearing ? State.CLEARING : State.IDLE;
            }
        };
    }

    private void applyOutput() {
        switch (state) {
            case DISABLED, FAULT, IDLE -> io.stop();
            case FEEDING -> {
                io.setSpindexerVoltage(SPINDEXER_FEED_VOLTAGE);
                io.setKickerVoltage(KICKER_FEED_VOLTAGE);
            }
            case CLEARING -> {
                io.setSpindexerVoltage(Volts.zero());
                io.setKickerVoltage(KICKER_CLEAR_VOLTAGE);
            }
            case EJECTING -> {
                io.setSpindexerVoltage(SPINDEXER_EJECT_VOLTAGE);
                io.setKickerVoltage(KICKER_EJECT_VOLTAGE);
            }
            case SYSID -> {
                // The SysId command drives one motor while the other stays at zero volts.
            }
        }
    }

    // TELEMETRY

    private void updateTelemetry() {
        var color =
                switch (state) {
                    case FEEDING -> new Color8Bit(Color.CHARTREUSE);
                    case CLEARING -> new Color8Bit(Color.DARK_ORANGE);
                    case EJECTING -> new Color8Bit(Color.CRIMSON);
                    case FAULT -> new Color8Bit(Color.DARK_RED);
                    default -> new Color8Bit(Color.DARK_GRAY);
                };
        var spindexerDeg = inputs.spindexerPosition.in(Degrees);
        var kickerDeg = inputs.kickerPosition.in(Degrees);
        for (int i = 0; i < 4; i++) {
            spindexerSpokes[i].setAngle(spindexerDeg + 90.0 * i);
            spindexerSpokes[i].setColor(color);
            kickerSpokes[i].setAngle(kickerDeg + 90.0 * i);
            kickerSpokes[i].setColor(color);
        }

        disconnectedAlert.set(state == State.FAULT);
        Mechanism2dCompat.recordOutput("Indexer/Mechanism2d", mechanism);
    }

    // SYSID

    private void runSysIdVoltage(Motor motor, Voltage voltage) {
        if (state == State.FAULT || RobotState.isDisabled()) {
            io.stop();
            return;
        }
        sysIdMotor = motor;
        if (motor == Motor.SPINDEXER) {
            io.setSpindexerVoltage(voltage);
            io.setKickerVoltage(Volts.zero());
        } else {
            io.setKickerVoltage(voltage);
            io.setSpindexerVoltage(Volts.zero());
        }
    }

    private void endSysId() {
        if (sysIdMotor != null) {
            sysIdMotor = null;
            goal = Goal.IDLE;
        }
        io.stop();
    }
}
