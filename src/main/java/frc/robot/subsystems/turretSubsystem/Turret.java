package frc.robot.subsystems.turretSubsystem;

import static frc.robot.subsystems.turretSubsystem.TurretConstants.Gains.*;
import static frc.robot.subsystems.turretSubsystem.TurretConstants.Geometry.*;
import static frc.robot.subsystems.turretSubsystem.TurretConstants.Motion.*;
import static frc.robot.subsystems.turretSubsystem.TurretConstants.SysId.*;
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
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * Turning to 190 degrees and turning to -170 degrees point us the same way. On our REBUILT turret
 * we have to pick an angle we can actually reach without hitting a stop.
 */
public class Turret implements Mechanism {
    // GOALS AND STATES

    public enum Goal {
        CENTER(Degrees.zero()),
        /** Follow the robot-relative target from {@link #setTrackingSupplier}. */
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

    /** A wrapped turret target and whether that direction fits inside our travel limits. */
    public record WrapResult(Angle angle, boolean reachable) {}

    // HARDWARE AND LOGGING

    private final TurretIO io;
    private final TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();
    private final SysIdRoutine sysIdRoutine;

    private final Alert disconnectedAlert =
            new Alert(
                    "turret-disconnected",
                    "Turret motor or CANcoder disconnected.",
                    Alert.Level.HIGH);
    private final Alert unseededAlert =
            new Alert(
                    "turret-unseeded",
                    "Turret absolute angle unresolved: CRT encoders disagree. Check offsets, then"
                            + " reseed.",
                    Alert.Level.HIGH);
    private final Alert jammedAlert =
            new Alert("turret-jammed", "Turret jammed. Set a new goal to retry.", Alert.Level.HIGH);

    // Top-down 2D stick view for AdvantageScope's Mechanism tab; the 3D aim line is in
    // TurretShooter.
    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Inches.of(40), Inches.of(40));
    private final LoggedMechanismLigament2d targetLigament;
    private final LoggedMechanismLigament2d measuredLigament;

    // STATE

    private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
    private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
    private final Timer stateTimer = new Timer();

    @AutoLogOutput(key = "Turret/State")
    private State state = State.DISABLED;

    @AutoLogOutput(key = "Turret/Goal")
    private Goal goal = Goal.CENTER;

    @AutoLogOutput(key = "Turret/TargetAngle")
    private Angle targetAngle = Degrees.zero();

    @AutoLogOutput(key = "Turret/TargetUnreachable")
    private boolean targetUnreachable = false;

    @AutoLogOutput(key = "Turret/AtGoal")
    private boolean atGoal = false;

    private Goal previousGoal = Goal.CENTER;
    private Supplier<Rotation2d> trackingTarget = () -> Rotation2d.ZERO;
    private Supplier<AngularVelocity> trackingVelocity = () -> RadiansPerSecond.zero();

    // After SysId, hold the angle we stopped at until we request another goal.
    private Angle heldAngle = null;

    private boolean jammed = false;
    private boolean sysIdActive = false;

    // CONSTRUCTION

    /** In replay, AdvantageKit supplies the sensor readings we recorded on the robot. */
    public static Turret create(Mode mode) {
        return switch (mode) {
            case REAL -> new Turret(new TurretIOTalonFX());
            case SIM -> new Turret(new TurretIOSim());
            case REPLAY -> new Turret(new TurretIO() {});
        };
    }

    public Turret(TurretIO io) {
        this.io = io;
        sysIdRoutine =
                new SysIdRoutine(
                        "Turret",
                        this,
                        this::runSysIdVoltage,
                        this::endSysId,
                        this::atSysIdLimit,
                        SYSID_CONFIG);

        var center = mechanism.getRoot("TurretCenter", Inches.of(20), Inches.of(20));
        center.append(
                new LoggedMechanismLigament2d(
                        "MinLimit", Inches.of(10), MIN_ANGLE, 2.0, new Color8Bit(Color.DARK_GRAY)));
        center.append(
                new LoggedMechanismLigament2d(
                        "MaxLimit", Inches.of(10), MAX_ANGLE, 2.0, new Color8Bit(Color.DARK_GRAY)));
        targetLigament =
                center.append(
                        new LoggedMechanismLigament2d(
                                "Target",
                                Inches.of(14),
                                Degrees.zero(),
                                3.0,
                                new Color8Bit(Color.YELLOW)));
        measuredLigament =
                center.append(
                        new LoggedMechanismLigament2d(
                                "Measured",
                                Inches.of(16),
                                Degrees.zero(),
                                6.0,
                                new Color8Bit(Color.CYAN)));

        stateTimer.start();
        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    /**
     * Picks the equivalent angle (target + whole turns) inside [min, max] closest to our current
     * position. If none fits inside the limits, clamps the closest equivalent to the middle of the
     * range and marks it unreachable.
     */
    public static WrapResult wrap(Rotation2d target, Angle current, Angle min, Angle max) {
        var t = target.getRotations();
        var now = current.in(Rotations);
        var lo = min.in(Rotations);
        var hi = max.in(Rotations);

        var best = Double.NaN;
        for (int k = (int) Math.floor(lo - t) - 1; k <= (int) Math.ceil(hi - t) + 1; k++) {
            var candidate = t + k;
            if (candidate < lo || candidate > hi) {
                continue;
            }
            if (Double.isNaN(best) || Math.abs(candidate - now) < Math.abs(best - now)) {
                best = candidate;
            }
        }
        if (!Double.isNaN(best)) {
            return new WrapResult(Rotations.of(best), true);
        }
        var nearestMiddle = t + Math.round((lo + hi) / 2.0 - t);
        return new WrapResult(Rotations.of(Math.clamp(nearestMiddle, lo, hi)), false);
    }

    // BINDINGS

    /** Press once to go to a goal and stay there. */
    public void bind(Trigger button, Goal target) {
        button.onTrue(goTo(target));
    }

    /** Let go of the button to return to the previous goal. */
    public void bindWhileHeld(Trigger button, Goal target) {
        button.whileTrue(hold(target));
    }

    // GOALS

    /** A new request also clears a jam so we can retry the move. */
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

    /**
     * Supply a robot-relative aim direction and how fast that angle is changing (counter-clockwise
     * positive, meaning target bearing rate minus robot yaw rate) for TRACKING mode.
     */
    public void setTrackingSupplier(
            Supplier<Rotation2d> robotRelativeTarget, Supplier<AngularVelocity> targetVelocity) {
        trackingTarget = robotRelativeTarget;
        trackingVelocity = targetVelocity;
    }

    public Goal getGoal() {
        return goal;
    }

    public State getState() {
        return state;
    }

    /** True once the turret has settled at the current goal. */
    public boolean atGoal() {
        return atGoal;
    }

    public Angle getAngle() {
        return inputs.position;
    }

    /** Whether the last target fit inside the travel limits. */
    public boolean isTargetReachable() {
        return !targetUnreachable;
    }

    public SysIdRoutine getSysIdRoutine() {
        return sysIdRoutine;
    }

    // COMMANDS

    /** Wait for the turret to settle. Check atGoal() afterwards since a fault or jam ends it. */
    public Command goTo(Goal target) {
        return run(coroutine -> {
                    setGoal(target);
                    coroutine.waitUntil(() -> atGoal() || jammed || state == State.FAULT);
                })
                .named("Turret GoTo " + target);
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
                .named("Turret Hold " + target);
    }

    /** Re-solves the absolute angle in CRT mode and finishes once seeded or on a fault. */
    public Command reseed() {
        return run(coroutine -> {
                    io.reseed();
                    coroutine.yield();
                    coroutine.waitUntil(() -> inputs.seeded || state == State.FAULT);
                })
                .named("Turret Reseed");
    }

    public Command sysIdAll() {
        return sysIdRoutine.all();
    }

    // STATE MACHINE

    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Turret", inputs);

        var target = calculateTarget();
        targetAngle = target.angle();
        targetUnreachable = !target.reachable();

        updateDetectors();
        var next = nextState(target);
        if (next != State.MOVING && next != State.AT_GOAL) {
            atGoalDebouncer.calculate(false);
        }
        if (next != state) {
            state = next;
            stateTimer.restart();
        }

        atGoal = state == State.AT_GOAL;
        applyOutput(target);
        updateTelemetry();
    }

    private void updateDetectors() {
        if (RobotState.isDisabled()
                || !inputs.motorConnected
                || !inputs.encoderAConnected
                || !inputs.encoderBConnected
                || !inputs.seeded) {
            jamDetector.reset();
            return;
        }

        // Accelerating draws current too, so we only call it a jam if the turret barely moves.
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

    private State nextState(WrapResult target) {
        if (!inputs.motorConnected
                || !inputs.encoderAConnected
                || !inputs.encoderBConnected
                || !inputs.seeded) {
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
        // We can pass through the target angle while overshooting, so require it to stay in range.
        var inTolerance = inputs.position.isNear(target.angle(), TOLERANCE);
        return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
    }

    private void applyOutput(WrapResult target) {
        switch (state) {
            case DISABLED, FAULT, JAMMED -> io.stop();
            case MOVING, AT_GOAL -> io.setPosition(target.angle(), feedforward());
            case SYSID -> {
                // The SysId command drives the motor.
            }
        }
    }

    private WrapResult calculateTarget() {
        if (heldAngle != null) {
            return new WrapResult(heldAngle, true);
        }
        if (goal == Goal.TRACKING) {
            return wrap(trackingTarget.get(), inputs.position, MIN_ANGLE, MAX_ANGLE);
        }
        var clamped =
                Math.clamp(goal.angle.in(Degrees), MIN_ANGLE.in(Degrees), MAX_ANGLE.in(Degrees));
        return new WrapResult(Degrees.of(clamped), true);
    }

    // Feeds the tracked target's angular velocity forward so the turret does not lag behind a
    // turning robot.
    private Voltage feedforward() {
        if (goal != Goal.TRACKING || heldAngle != null || targetUnreachable) {
            return Volts.zero();
        }
        return Volts.of(V * trackingVelocity.get().in(RotationsPerSecond));
    }

    // TELEMETRY

    private void updateTelemetry() {
        var connected =
                inputs.motorConnected && inputs.encoderAConnected && inputs.encoderBConnected;
        disconnectedAlert.set(!connected);
        unseededAlert.set(connected && !inputs.seeded);
        jammedAlert.set(state == State.JAMMED);
        measuredLigament.setAngle(inputs.position);
        targetLigament.setAngle(targetAngle);
        Mechanism2dCompat.recordOutput("Turret/Mechanism2d", mechanism);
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
        if (!inputs.seeded || jammed || state == State.FAULT || RobotState.isDisabled()) {
            return true;
        }
        return direction == Direction.FORWARD
                ? inputs.position.gte(MAX_ANGLE.minus(SYSID_LIMIT_MARGIN))
                : inputs.position.lte(MIN_ANGLE.plus(SYSID_LIMIT_MARGIN));
    }
}
