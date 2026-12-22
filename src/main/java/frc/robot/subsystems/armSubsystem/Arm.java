package frc.robot.subsystems.armSubsystem;

import static frc.robot.subsystems.armSubsystem.ArmConstants.Geometry.*;
import static frc.robot.subsystems.armSubsystem.ArmConstants.Motion.*;
import static frc.robot.subsystems.armSubsystem.ArmConstants.Simulation.*;
import static frc.robot.subsystems.armSubsystem.ArmConstants.SysId.*;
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
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * For a CRESCENDO shooter, we need a steeper angle at the subwoofer than we do at the podium. The
 * CANcoder tells us where the arm is as soon as we turn the robot on.
 */
public class Arm implements Mechanism {
    // GOALS AND STATES

    /** Each goal is an angle from horizontal. TRACKING follows setTrackingSupplier(). */
    public enum Goal {
        STOW(Degrees.of(-10)),
        INTAKE(Degrees.of(-5)),
        SUBWOOFER(Degrees.of(55)),
        PODIUM(Degrees.of(32)),
        AMP(Degrees.of(100)),
        TRAP(Degrees.of(110)),
        TRACKING(null);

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

    private final ArmIO io;
    private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
    private final SysIdRoutine sysIdRoutine;

    private final Alert disconnectedAlert =
            new Alert("arm-disconnected", "Arm motor or CANcoder disconnected.", Alert.Level.HIGH);
    private final Alert jammedAlert =
            new Alert("arm-jammed", "Arm jammed. Set a new goal to retry.", Alert.Level.HIGH);

    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Feet.of(5), Feet.of(5));
    private final LoggedMechanismLigament2d targetLigament;
    private final LoggedMechanismLigament2d measuredLigament;

    // STATE

    private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
    private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
    private final Timer stateTimer = new Timer();

    @AutoLogOutput(key = "Arm/State")
    private State state = State.DISABLED;

    @AutoLogOutput(key = "Arm/Goal")
    private Goal goal = Goal.STOW;

    @AutoLogOutput(key = "Arm/TargetAngle")
    private Angle targetAngle = Goal.STOW.angle;

    private Goal previousGoal = Goal.STOW;
    private Supplier<Angle> trackingSupplier = () -> Goal.STOW.angle;

    // After SysId, hold the angle we stopped at until we request another goal.
    private Angle heldAngle = null;

    private boolean jammed = false;
    private boolean sysIdActive = false;

    @AutoLogOutput(key = "Arm/AtGoal")
    private boolean atGoal = false;

    // CONSTRUCTION

    /** In replay, AdvantageKit supplies the sensor readings we recorded on the robot. */
    public static Arm create(Mode mode) {
        return switch (mode) {
            case REAL -> new Arm(new ArmIOTalonFX());
            case SIM -> new Arm(new ArmIOSim());
            case REPLAY -> new Arm(new ArmIO() {});
        };
    }

    public Arm(ArmIO io) {
        this.io = io;
        sysIdRoutine =
                new SysIdRoutine(
                        "Arm",
                        this,
                        this::runSysIdVoltage,
                        this::endSysId,
                        this::atSysIdLimit,
                        SYSID_CONFIG);

        mechanism
                .getRoot("Tower", Feet.of(2), Inches.of(6))
                .append(
                        new LoggedMechanismLigament2d(
                                "Support",
                                Inches.of(12),
                                Degrees.of(90),
                                6,
                                new Color8Bit(Color.DARK_GRAY)));
        var pivot = mechanism.getRoot("ArmPivot", Feet.of(2), Inches.of(18));
        targetLigament =
                pivot.append(
                        new LoggedMechanismLigament2d(
                                "Target",
                                ARM_LENGTH,
                                Goal.STOW.angle,
                                3,
                                new Color8Bit(Color.DARK_GRAY)));
        measuredLigament =
                pivot.append(
                        new LoggedMechanismLigament2d(
                                "Measured",
                                ARM_LENGTH,
                                SIM_STARTING_ANGLE,
                                6,
                                new Color8Bit(Color.CYAN)));

        stateTimer.start();
        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    // BINDINGS

    /** Press once to move the arm to an angle and stay there. */
    public void bind(Trigger button, Goal target) {
        button.onTrue(goTo(target));
    }

    /** Let go of the button to return to the previous goal. */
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

    /** Use TRACKING when the angle we want changes continuously (like aiming at a target). */
    public void setTrackingSupplier(Supplier<Angle> supplier) {
        trackingSupplier = supplier;
    }

    public Goal getGoal() {
        return goal;
    }

    public State getState() {
        return state;
    }

    /** True once the arm has settled at the current goal. */
    public boolean atGoal() {
        return atGoal;
    }

    public Angle getAngle() {
        return inputs.position;
    }

    public SysIdRoutine getSysIdRoutine() {
        return sysIdRoutine;
    }

    // COMMANDS

    /** Wait for the move to finish. Check atGoal() before shooting since a fault ends it too. */
    public Command goTo(Goal target) {
        return run(coroutine -> {
                    setGoal(target);
                    coroutine.waitUntil(() -> atGoal() || jammed || state == State.FAULT);
                })
                .named("Arm GoTo " + target);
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
                .named("Arm Hold " + target);
    }

    public Command sysIdQuasistatic(Direction direction) {
        return sysIdRoutine.quasistatic(direction);
    }

    public Command sysIdDynamic(Direction direction) {
        return sysIdRoutine.dynamic(direction);
    }

    public Command sysIdAll() {
        return sysIdRoutine.all();
    }

    // STATE MACHINE

    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Arm", inputs);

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

        // We draw high current accelerating too, so we only call it a jam if we are barely moving.
        if (state == State.MOVING) {
            var barelyMoving =
                    inputs.velocity.abs(DegreesPerSecond) < STALL_VELOCITY.in(DegreesPerSecond);
            var stalled = jamDetector.update(inputs.statorCurrent, barelyMoving);
            var timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
            if (stalled || timedOut) {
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
        // We can pass through the right angle on our way to overshooting it.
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
        Angle target;
        if (heldAngle != null) {
            target = heldAngle;
        } else if (goal == Goal.TRACKING) {
            target = trackingSupplier.get();
        } else {
            target = goal.angle;
        }
        return Degrees.of(
                Math.clamp(target.in(Degrees), MIN_ANGLE.in(Degrees), MAX_ANGLE.in(Degrees)));
    }

    // TELEMETRY

    private void updateTelemetry() {
        measuredLigament.setAngle(inputs.position);
        targetLigament.setAngle(targetAngle);
        disconnectedAlert.set(state == State.FAULT);
        jammedAlert.set(state == State.JAMMED);
        Mechanism2dCompat.recordOutput("Arm/Mechanism2d", mechanism);
    }

    // SYSID

    private void runSysIdVoltage(Voltage voltage) {
        if (state == State.FAULT || RobotState.isDisabled()) {
            io.stop();
            return;
        }
        sysIdActive = true;
        io.setVoltage(voltage);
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
