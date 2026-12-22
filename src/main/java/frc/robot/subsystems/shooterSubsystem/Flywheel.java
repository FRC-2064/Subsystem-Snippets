package frc.robot.subsystems.shooterSubsystem;

import static frc.robot.subsystems.shooterSubsystem.ShooterConstants.Flywheel.Motion.*;
import static frc.robot.subsystems.shooterSubsystem.ShooterConstants.Flywheel.SysId.*;
import static org.wpilib.units.Units.*;

import frc.robot.Constants.Mode;
import frc.robot.lib.Mechanism2dCompat;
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
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * A ball takes energy out of the flywheel. If we were up to speed a second ago, we may just be
 * recovering from a shot. If we asked for a different RPM, we need to wait before we feed.
 */
public class Flywheel implements Mechanism {
    // GOALS AND STATES

    public enum Goal {
        IDLE,
        /** Follow the speed from {@link #setTrackingSupplier} (normally the shot map). */
        TRACKING
    }

    public enum State {
        DISABLED,
        FAULT,
        IDLE,
        SPINUP,
        AT_SPEED,
        RECOVERING,
        SYSID
    }

    // HARDWARE AND LOGGING

    private final FlywheelIO io;
    private final FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();
    private final SysIdRoutine sysIdRoutine;
    private final Alert disconnectedAlert =
            new Alert("flywheel-disconnected", "Flywheel motor disconnected.", Alert.Level.HIGH);

    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Inches.of(32), Inches.of(32));
    private final LoggedMechanismLigament2d[] spokes = new LoggedMechanismLigament2d[4];

    // STATE

    private final Debouncer atSpeedDebouncer = new Debouncer(AT_SPEED_DEBOUNCE.in(Seconds));

    @AutoLogOutput(key = "Flywheel/State")
    private State state = State.DISABLED;

    @AutoLogOutput(key = "Flywheel/Goal")
    private Goal goal = Goal.IDLE;

    @AutoLogOutput(key = "Flywheel/TargetVelocity")
    private AngularVelocity targetVelocity = RPM.zero();

    @AutoLogOutput(key = "Flywheel/AtSpeed")
    private boolean atSpeed = false;

    @AutoLogOutput(key = "Flywheel/ShotDetected")
    private boolean shotDetected = false;

    @AutoLogOutput(key = "Flywheel/ShotCount")
    private int shotCount = 0;

    private Supplier<AngularVelocity> trackingSupplier = () -> RPM.zero();
    private boolean sysIdActive = false;
    private double atSpeedTargetRpm = 0.0;

    // CONSTRUCTION

    /** In replay, AdvantageKit supplies the sensor readings we recorded on the robot. */
    public static Flywheel create(Mode mode) {
        return switch (mode) {
            case REAL -> new Flywheel(new FlywheelIOTalonFX());
            case SIM -> new Flywheel(new FlywheelIOSim());
            case REPLAY -> new Flywheel(new FlywheelIO() {});
        };
    }

    public Flywheel(FlywheelIO io) {
        this.io = io;
        sysIdRoutine =
                new SysIdRoutine(
                        "Flywheel",
                        this,
                        this::runSysIdVoltage,
                        this::endSysId,
                        this::atSysIdLimit,
                        SYSID_CONFIG);

        var base = mechanism.getRoot("FlywheelBase", Inches.of(14), Inches.of(6));
        base.append(
                new LoggedMechanismLigament2d(
                        "Mount",
                        Inches.of(12),
                        Degrees.of(90),
                        5.0,
                        new Color8Bit(Color.DARK_GRAY)));
        var hub = mechanism.getRoot("FlywheelHub", Inches.of(14), Inches.of(18));
        for (int i = 0; i < 4; i++) {
            spokes[i] =
                    hub.append(
                            new LoggedMechanismLigament2d(
                                    "Spoke" + i,
                                    Inches.of(3),
                                    Degrees.of(90.0 * i),
                                    5.0,
                                    new Color8Bit(Color.DARK_GRAY)));
        }

        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    // BINDINGS

    /** Press once to switch to this goal and stay there until another goal is requested. */
    public void bind(Trigger button, Goal target) {
        button.onTrue(run(coroutine -> setGoal(target)).named("Flywheel " + target));
    }

    /** Let go of the button to return to IDLE and let the flywheel coast down. */
    public void bindWhileHeld(Trigger button, Goal target) {
        button.whileTrue(hold(target));
    }

    // GOALS

    public void setGoal(Goal newGoal) {
        if (goal != newGoal) {
            goal = newGoal;
            atSpeed = false;
            atSpeedDebouncer.calculate(false);
        }
    }

    /** Speed followed while the goal is TRACKING. */
    public void setTrackingSupplier(Supplier<AngularVelocity> supplier) {
        trackingSupplier = supplier;
    }

    public Goal getGoal() {
        return goal;
    }

    public State getState() {
        return state;
    }

    /** True once the flywheel has held its target speed for the debounce time. */
    public boolean atSpeed() {
        return atSpeed;
    }

    public AngularVelocity getVelocity() {
        return inputs.velocity;
    }

    /** Shots detected since boot by watching for speed dips while the target was steady. */
    public int getShotCount() {
        return shotCount;
    }

    public SysIdRoutine getSysIdRoutine() {
        return sysIdRoutine;
    }

    // COMMANDS

    /** Starts tracking and finishes once at speed or on a fault. Keeps tracking afterwards. */
    public Command spinUp() {
        return run(coroutine -> {
                    setGoal(Goal.TRACKING);
                    coroutine.waitUntil(() -> atSpeed() || state == State.FAULT);
                })
                .named("Flywheel Spin Up");
    }

    /** Holds a goal while the command runs, then returns to IDLE. */
    public Command hold(Goal target) {
        return run(coroutine -> {
                    setGoal(target);
                    coroutine.park();
                })
                .whenExited(() -> setGoal(Goal.IDLE))
                .named("Flywheel Hold " + target);
    }

    public Command sysIdAll() {
        return sysIdRoutine.all();
    }

    // STATE MACHINE

    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Flywheel", inputs);

        targetVelocity = calculateTargetVelocity();
        var next = nextState(targetVelocity);
        if (next != State.SPINUP && next != State.AT_SPEED && next != State.RECOVERING) {
            atSpeedDebouncer.calculate(false);
        }

        shotDetected = false;
        if (next == State.AT_SPEED) {
            // Refresh every loop while AT_SPEED so shot detection still works during
            // shoot-on-the-move.
            atSpeedTargetRpm = targetVelocity.in(RPM);
        }
        if (next != state) {
            if (state == State.AT_SPEED && next == State.RECOVERING) {
                var dipped = inputs.velocity.in(RPM) < targetVelocity.in(RPM) - TOLERANCE.in(RPM);
                var targetSteady =
                        Math.abs(targetVelocity.in(RPM) - atSpeedTargetRpm) < TOLERANCE.in(RPM);
                if (dipped && targetSteady) {
                    shotCount++;
                    shotDetected = true;
                }
            }
            state = next;
        }

        atSpeed = state == State.AT_SPEED;
        applyOutput(targetVelocity);
        updateTelemetry();
    }

    private State nextState(AngularVelocity target) {
        if (!inputs.leaderConnected || !inputs.followerConnected) {
            return State.FAULT;
        }
        if (RobotState.isDisabled()) {
            return State.DISABLED;
        }
        if (sysIdActive) {
            return State.SYSID;
        }
        if (goal == Goal.IDLE) {
            return State.IDLE;
        }
        var inTolerance = inputs.velocity.isNear(target, TOLERANCE);
        if (atSpeedDebouncer.calculate(inTolerance)) {
            return State.AT_SPEED;
        }
        // Only treat a steady-target dip as RECOVERING; a large setpoint jump returns to SPINUP so
        // the coordinator does not keep feeding at the wrong RPM.
        var targetSteady = Math.abs(target.in(RPM) - atSpeedTargetRpm) < TOLERANCE.in(RPM);
        return (state == State.AT_SPEED || state == State.RECOVERING) && targetSteady
                ? State.RECOVERING
                : State.SPINUP;
    }

    private void applyOutput(AngularVelocity target) {
        switch (state) {
            case DISABLED, FAULT, IDLE -> io.stop();
            case SPINUP, AT_SPEED, RECOVERING -> io.setVelocity(target);
            case SYSID -> {
                // The SysId command drives the motors.
            }
        }
    }

    private AngularVelocity calculateTargetVelocity() {
        if (goal == Goal.IDLE) {
            return RPM.zero();
        }
        return RPM.of(Math.clamp(trackingSupplier.get().in(RPM), 0.0, MAX_VELOCITY.in(RPM)));
    }

    // TELEMETRY

    private void updateTelemetry() {
        var color =
                switch (state) {
                    case AT_SPEED -> new Color8Bit(Color.CHARTREUSE);
                    case SPINUP -> new Color8Bit(Color.DARK_ORANGE);
                    case RECOVERING -> new Color8Bit(Color.CORAL);
                    case FAULT -> new Color8Bit(Color.CRIMSON);
                    default -> new Color8Bit(Color.DARK_GRAY);
                };
        var deg = inputs.position.in(Degrees);
        for (int i = 0; i < 4; i++) {
            spokes[i].setAngle(deg + 90.0 * i);
            spokes[i].setColor(color);
        }
        disconnectedAlert.set(state == State.FAULT);
        Mechanism2dCompat.recordOutput("Flywheel/Mechanism2d", mechanism);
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
            goal = Goal.IDLE;
        }
        io.stop();
    }

    private boolean atSysIdLimit(Direction direction) {
        if (state == State.FAULT || RobotState.isDisabled()) {
            return true;
        }
        return direction == Direction.FORWARD
                ? inputs.velocity.gte(SYSID_MAX_VELOCITY)
                : inputs.velocity.lte(SYSID_MAX_VELOCITY.times(-1));
    }
}
