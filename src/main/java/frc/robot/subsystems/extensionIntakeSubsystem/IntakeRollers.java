package frc.robot.subsystems.extensionIntakeSubsystem;

import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Rollers.Control.*;
import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Rollers.SysId.*;
import static org.wpilib.units.Units.*;

import frc.robot.Constants.Mode;
import frc.robot.lib.Mechanism2dCompat;
import frc.robot.lib.StallDetector;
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
 * Extension intake rollers with current-based game piece detection. We wait out the spin-up spike
 * before looking for a stall, then latch the piece until we eject it or clear it after a handoff.
 */
public class IntakeRollers implements Mechanism {
    // GOALS AND STATES

    public enum Goal {
        IDLE,
        INTAKE,
        /**
         * Spin forward continuously to feed pieces into the indexer, clearing any latched piece.
         */
        FEED,
        EJECT,
        /** Treat the intake as holding a piece (for example a preload) and hold it. */
        HOLD
    }

    public enum State {
        DISABLED,
        FAULT,
        IDLE,
        INTAKING,
        FEEDING,
        HAS_PIECE,
        EJECTING,
        SYSID
    }

    // HARDWARE AND LOGGING

    private final IntakeRollersIO io;
    private final IntakeRollersIOInputsAutoLogged inputs = new IntakeRollersIOInputsAutoLogged();
    private final SysIdRoutine sysIdRoutine;

    private final Alert disconnectedAlert =
            new Alert(
                    "extensionintake-rollers-disconnected",
                    "Extension intake roller motor disconnected.",
                    Alert.Level.HIGH);

    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Feet.of(4), Feet.of(2.5));
    private final LoggedMechanismLigament2d[] rollerSpokes = new LoggedMechanismLigament2d[4];

    // STATE

    private final StallDetector pieceDetector = new StallDetector(PIECE_CURRENT, PIECE_DEBOUNCE);
    private final Timer stateTimer = new Timer();

    @AutoLogOutput(key = "ExtensionIntake/Rollers/State")
    private State state = State.DISABLED;

    @AutoLogOutput(key = "ExtensionIntake/Rollers/Goal")
    private Goal goal = Goal.IDLE;

    @AutoLogOutput(key = "ExtensionIntake/Rollers/HasPiece")
    private boolean hasPiece = false;

    private boolean sysIdActive = false;

    // CONSTRUCTION

    /** In replay, AdvantageKit supplies the sensor readings we recorded on the robot. */
    public static IntakeRollers create(Mode mode) {
        return switch (mode) {
            case REAL -> new IntakeRollers(new IntakeRollersIOTalonFX());
            case SIM -> new IntakeRollers(new IntakeRollersIOSim());
            case REPLAY -> new IntakeRollers(new IntakeRollersIO() {});
        };
    }

    public IntakeRollers(IntakeRollersIO io) {
        this.io = io;
        sysIdRoutine =
                new SysIdRoutine(
                        "ExtensionIntake/Rollers",
                        this,
                        this::runSysIdVoltage,
                        this::endSysId,
                        direction -> state == State.FAULT || RobotState.isDisabled(),
                        SYSID_CONFIG);

        var hub = mechanism.getRoot("RollerHub", Inches.of(40), Inches.of(6));
        for (int i = 0; i < 4; i++) {
            rollerSpokes[i] =
                    hub.append(
                            new LoggedMechanismLigament2d(
                                    "RollerSpoke" + i,
                                    Inches.of(2),
                                    Degrees.of(90 * i),
                                    4,
                                    new Color8Bit(Color.DARK_GRAY)));
        }

        stateTimer.start();
        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    // BINDINGS

    /** Press once to switch to this roller goal until something else changes it. */
    public void bind(Trigger button, Goal target) {
        button.onTrue(runGoal(target));
    }

    /** Run this roller goal while the button is held, then return to IDLE on release. */
    public void bindWhileHeld(Trigger button, Goal target) {
        button.whileTrue(hold(target));
    }

    // GOALS

    public void setGoal(Goal target) {
        if (target == Goal.HOLD) {
            hasPiece = true;
        } else if (target == Goal.FEED) {
            hasPiece = false;
        }
        goal = target;
    }

    /** Clears the latched game-piece flag, for example after handing off to another mechanism. */
    public void clearPiece() {
        hasPiece = false;
    }

    public Goal getGoal() {
        return goal;
    }

    public State getState() {
        return state;
    }

    public boolean hasGamePiece() {
        return hasPiece;
    }

    public SysIdRoutine getSysIdRoutine() {
        return sysIdRoutine;
    }

    // COMMANDS

    /** Switch the rollers to this goal and finish immediately. */
    public Command runGoal(Goal target) {
        return run(coroutine -> setGoal(target)).named("ExtensionIntakeRollers Set " + target);
    }

    /** Holds a goal while the command runs, then returns to IDLE on exit. */
    public Command hold(Goal target) {
        return run(coroutine -> {
                    setGoal(target);
                    coroutine.park();
                })
                .whenExited(() -> setGoal(Goal.IDLE))
                .named("ExtensionIntakeRollers Hold " + target);
    }

    /** Intakes until a piece is detected or a fault occurs, then idles while keeping it held. */
    public Command intakeUntilPiece() {
        return run(coroutine -> {
                    setGoal(Goal.INTAKE);
                    coroutine.waitUntil(() -> hasGamePiece() || state == State.FAULT);
                })
                .whenExited(() -> setGoal(Goal.IDLE))
                .named("ExtensionIntakeRollers Intake Until Piece");
    }

    public Command sysIdAll() {
        return sysIdRoutine.all();
    }

    // STATE MACHINE

    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("ExtensionIntake/Rollers", inputs);

        updateDetectors();
        var next = nextState();
        if (next != state) {
            state = next;
            stateTimer.restart();
        }
        applyOutput();
        updateTelemetry();
    }

    private void updateDetectors() {
        if (RobotState.isDisabled() || !inputs.connected) {
            pieceDetector.reset();
            return;
        }

        // Wait through the startup surge so accelerating the rollers doesn't look like a piece.
        if (state == State.INTAKING && stateTimer.hasElapsed(SPINUP_GRACE)) {
            var barelyMoving =
                    inputs.velocity.abs(RotationsPerSecond) < PIECE_VELOCITY.in(RotationsPerSecond);
            if (pieceDetector.update(inputs.statorCurrent, barelyMoving)) {
                hasPiece = true;
            }
        } else {
            pieceDetector.reset();
        }

        if (state == State.EJECTING && stateTimer.hasElapsed(EJECT_TIME)) {
            hasPiece = false;
        }
    }

    private State nextState() {
        if (!inputs.connected) {
            return State.FAULT;
        }
        if (RobotState.isDisabled()) {
            return State.DISABLED;
        }
        if (sysIdActive) {
            return State.SYSID;
        }
        return switch (goal) {
            case EJECT -> State.EJECTING;
            case FEED -> State.FEEDING;
            case INTAKE -> hasPiece ? State.HAS_PIECE : State.INTAKING;
            case IDLE, HOLD -> hasPiece ? State.HAS_PIECE : State.IDLE;
        };
    }

    private void applyOutput() {
        switch (state) {
            case DISABLED, FAULT, IDLE -> io.stop();
            case INTAKING, FEEDING -> io.setVoltage(INTAKE_VOLTAGE);
            case HAS_PIECE -> io.setVoltage(HOLD_VOLTAGE);
            case EJECTING -> io.setVoltage(EJECT_VOLTAGE);
            case SYSID -> {
                // The SysId command drives the motor.
            }
        }
    }

    // TELEMETRY

    private void updateTelemetry() {
        var color =
                switch (state) {
                    case INTAKING, FEEDING -> new Color8Bit(Color.CHARTREUSE);
                    case HAS_PIECE -> new Color8Bit(Color.DARK_ORANGE);
                    case EJECTING -> new Color8Bit(Color.CRIMSON);
                    case FAULT -> new Color8Bit(Color.DARK_RED);
                    default -> new Color8Bit(Color.DARK_GRAY);
                };
        var deg = inputs.position.in(Degrees);
        for (int i = 0; i < 4; i++) {
            rollerSpokes[i].setAngle(deg + 90.0 * i);
            rollerSpokes[i].setColor(color);
        }
        disconnectedAlert.set(state == State.FAULT);
        Mechanism2dCompat.recordOutput("ExtensionIntake/Rollers/Mechanism2d", mechanism);
    }

    // SYSID

    private void runSysIdVoltage(Voltage v) {
        if (state == State.FAULT || RobotState.isDisabled()) {
            io.stop();
            return;
        }
        sysIdActive = true;
        io.setVoltage(v);
    }

    private void endSysId() {
        if (sysIdActive) {
            sysIdActive = false;
            goal = Goal.IDLE;
        }
        io.stop();
    }
}
