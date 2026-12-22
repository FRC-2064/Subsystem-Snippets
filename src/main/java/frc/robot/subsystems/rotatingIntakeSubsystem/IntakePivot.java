package frc.robot.subsystems.rotatingIntakeSubsystem;

import static frc.robot.subsystems.rotatingIntakeSubsystem.RotatingIntakeConstants.Pivot.Geometry.*;
import static frc.robot.subsystems.rotatingIntakeSubsystem.RotatingIntakeConstants.Pivot.Motion.*;
import static frc.robot.subsystems.rotatingIntakeSubsystem.RotatingIntakeConstants.Pivot.Simulation.*;
import static frc.robot.subsystems.rotatingIntakeSubsystem.RotatingIntakeConstants.Pivot.SysId.*;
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
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * This CRESCENDO intake swings down to pick up a note. The rollers have their own motor, so we can
 * keep running them while we bring the intake back up.
 */
public class IntakePivot implements Mechanism {
    // GOALS AND STATES

    /** Named pivot angles measured from horizontal. */
    public enum Goal {
        STOW(Degrees.of(105)),
        DEPLOYED(Degrees.of(-5)),
        HANDOFF(Degrees.of(80));

        private final Angle angle;

        Goal(Angle angle) {
            this.angle = angle;
        }
    }

    public enum State {
        DISABLED,
        FAULT,
        MOVING,
        AT_GOAL,
        JAMMED,
        SYSID
    }

    // HARDWARE AND LOGGING

    private final IntakePivotIO io;
    private final IntakePivotIOInputsAutoLogged inputs = new IntakePivotIOInputsAutoLogged();
    private final SysIdRoutine sysIdRoutine;

    private final Alert disconnectedAlert =
            new Alert(
                    "intakepivot-disconnected",
                    "Intake pivot motor or CANcoder disconnected.",
                    Alert.Level.HIGH);
    private final Alert jammedAlert =
            new Alert(
                    "intakepivot-jammed",
                    "Intake pivot jammed. Set a new goal to retry.",
                    Alert.Level.HIGH);

    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Feet.of(5), Feet.of(3.5));
    private final LoggedMechanismLigament2d targetLigament;
    private final LoggedMechanismLigament2d measuredLigament;

    // STATE

    private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
    private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
    private final Timer stateTimer = new Timer();

    @AutoLogOutput(key = "IntakePivot/State")
    private State state = State.DISABLED;

    @AutoLogOutput(key = "IntakePivot/Goal")
    private Goal goal = Goal.STOW;

    @AutoLogOutput(key = "IntakePivot/TargetAngle")
    private Angle targetAngle = Goal.STOW.angle;

    private Goal previousGoal = Goal.STOW;

    // After SysId, hold the angle we stopped at until we request another goal.
    private Angle heldAngle = null;

    private boolean jammed = false;
    private boolean sysIdActive = false;

    @AutoLogOutput(key = "IntakePivot/AtGoal")
    private boolean atGoal = false;

    // CONSTRUCTION

    /** In replay, AdvantageKit supplies the sensor readings we recorded on the robot. */
    public static IntakePivot create(Mode mode) {
        return switch (mode) {
            case REAL -> new IntakePivot(new IntakePivotIOTalonFX());
            case SIM -> new IntakePivot(new IntakePivotIOSim());
            case REPLAY -> new IntakePivot(new IntakePivotIO() {});
        };
    }

    public IntakePivot(IntakePivotIO io) {
        this.io = io;
        sysIdRoutine =
                new SysIdRoutine(
                        "IntakePivot",
                        this,
                        this::runSysIdVoltage,
                        this::endSysId,
                        this::atSysIdLimit,
                        SYSID_CONFIG);

        var pivot = mechanism.getRoot("IntakePivot", Inches.of(42), Inches.of(8));
        targetLigament =
                pivot.append(
                        new LoggedMechanismLigament2d(
                                "Target",
                                PIVOT_TYPE.simLength,
                                Goal.STOW.angle,
                                3,
                                new Color8Bit(Color.DARK_GRAY)));
        measuredLigament =
                pivot.append(
                        new LoggedMechanismLigament2d(
                                "Measured",
                                PIVOT_TYPE.simLength,
                                SIM_STARTING_ANGLE,
                                6,
                                new Color8Bit(Color.DARK_ORANGE)));

        stateTimer.start();
        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    // BINDINGS

    /** Press once to move the pivot to an angle and stay there. */
    public void bind(Trigger button, Goal target) {
        button.onTrue(goTo(target));
    }

    /** Hold the button to move to this angle, then return to the previous goal on release. */
    public void bindWhileHeld(Trigger button, Goal target) {
        button.whileTrue(hold(target));
    }

    // GOALS

    /** A new request lets us retry a move after a jam. */
    public void setGoal(Goal target) {
        if (goal != target || heldAngle != null || jammed) {
            goal = target;
            heldAngle = null;
            jammed = false;
            atGoal = false;
            atGoalDebouncer.calculate(false);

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

    /** True once the pivot has settled at the current goal. */
    public boolean atGoal() {
        return atGoal;
    }

    @AutoLogOutput(key = "IntakePivot/Angle")
    public Angle getAngle() {
        return Degrees.of(inputs.position.in(Degrees));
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
                .named("IntakePivot GoTo " + target);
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
                .named("IntakePivot Hold " + target);
    }

    public Command sysIdAll() {
        return sysIdRoutine.all();
    }

    // STATE MACHINE

    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("IntakePivot", inputs);

        updateDetectors();
        targetAngle = calculateTargetAngle();
        var next = nextState(targetAngle);
        if (next != State.MOVING && next != State.AT_GOAL) {
            atGoalDebouncer.calculate(false);
        }
        if (next != state) {
            state = next;
            stateTimer.restart();
        }

        atGoal = state == State.AT_GOAL;
        applyOutput(targetAngle);
        updateTelemetry();
    }

    private void updateDetectors() {
        if (RobotState.isDisabled() || !inputs.motorConnected || !inputs.encoderConnected) {
            jamDetector.reset();
            return;
        }

        // We draw high current starting a swing too, so we also check how fast the pivot is moving.
        if (state == State.MOVING) {
            var barelyMoving =
                    inputs.velocity.abs(DegreesPerSecond) < STALL_VELOCITY.in(DegreesPerSecond);
            if (jamDetector.update(inputs.statorCurrent, barelyMoving)
                    || stateTimer.hasElapsed(MOVE_TIMEOUT)) {
                jammed = true;
            }
        } else {
            jamDetector.reset();
        }
    }

    private State nextState(Angle target) {
        if (!inputs.motorConnected || !inputs.encoderConnected) {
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
        var inTolerance = inputs.position.isNear(target, TOLERANCE);
        return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
    }

    private void applyOutput(Angle target) {
        switch (state) {
            case DISABLED, FAULT, JAMMED -> io.stop();
            case MOVING, AT_GOAL -> io.setPosition(target);
            case SYSID -> {
                // The SysId command drives the motor.
            }
        }
    }

    private Angle calculateTargetAngle() {
        var target = heldAngle != null ? heldAngle : goal.angle;
        return Degrees.of(
                Math.clamp(target.in(Degrees), MIN_ANGLE.in(Degrees), MAX_ANGLE.in(Degrees)));
    }

    // TELEMETRY

    private void updateTelemetry() {
        measuredLigament.setAngle(inputs.position);
        targetLigament.setAngle(targetAngle);
        disconnectedAlert.set(state == State.FAULT);
        jammedAlert.set(state == State.JAMMED);
        Mechanism2dCompat.recordOutput("IntakePivot/Mechanism2d", mechanism);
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
            heldAngle = inputs.position;
        }
        io.stop();
    }

    private boolean atSysIdLimit(Direction direction) {
        if (jammed || state == State.FAULT || RobotState.isDisabled()) {
            return true;
        }

        return direction == Direction.FORWARD
                ? inputs.position.gte(MAX_ANGLE.minus(SYSID_LIMIT_MARGIN))
                : inputs.position.lte(MIN_ANGLE.plus(SYSID_LIMIT_MARGIN));
    }
}
