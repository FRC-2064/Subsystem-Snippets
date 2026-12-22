package frc.robot.subsystems.doubleArmSubsystem;

import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.Geometry.*;
import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.Motion.*;
import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.Simulation.*;
import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.SysId.*;
import static org.wpilib.units.Units.*;

import frc.robot.Constants.Mode;
import frc.robot.lib.Mechanism2dCompat;
import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import frc.robot.subsystems.doubleArmSubsystem.DoubleArmDynamics.JointVoltages;
import frc.robot.subsystems.doubleArmSubsystem.DoubleArmKinematics.JointAngles;
import java.util.Optional;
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
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * In CHARGED UP we had to reach different spots for cones and cubes. We can give this arm a point
 * on the grid and work out what angles we need at the shoulder and elbow.
 */
public class DoubleArm implements Mechanism {
    // GOALS AND STATES

    /** Named poses. Points are (x forward, z up) from the shoulder pivot. */
    public enum Goal {
        STOW(new JointAngles(Degrees.of(85), Degrees.of(-155))),
        GROUND_CUBE(new Translation2d(Inches.of(32), Inches.of(-20))),
        GROUND_CONE(new Translation2d(Inches.of(34), Inches.of(-18))),
        SUBSTATION(new Translation2d(Inches.of(28), Inches.of(20))),
        MID_CUBE(new Translation2d(Inches.of(40), Inches.of(5))),
        MID_CONE(new Translation2d(Inches.of(42), Inches.of(12))),
        HIGH_CUBE(new Translation2d(Inches.of(48), Inches.of(14))),
        HIGH_CONE(new Translation2d(Inches.of(48), Inches.of(24))),
        /** Follows the point from {@link #setTrackingSupplier}. */
        TRACKING();

        private final JointAngles joints;
        private final Translation2d point;

        Goal(JointAngles joints) {
            this.joints = joints;
            this.point = null;
        }

        Goal(Translation2d point) {
            this.joints = null;
            this.point = point;
        }

        Goal() {
            this.joints = null;
            this.point = null;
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

    private enum Joint {
        SHOULDER,
        ELBOW
    }

    // HARDWARE AND LOGGING

    private final DoubleArmIO io;
    private final DoubleArmIOInputsAutoLogged inputs = new DoubleArmIOInputsAutoLogged();
    private final DoubleArmKinematics kinematics =
            new DoubleArmKinematics(
                    SHOULDER_LENGTH,
                    ELBOW_LENGTH,
                    ELBOW_UP,
                    SHOULDER_MIN,
                    SHOULDER_MAX,
                    ELBOW_MIN,
                    ELBOW_MAX);
    private final DoubleArmDynamics dynamics = new DoubleArmDynamics();
    private final SysIdRoutine shoulderSysId;
    private final SysIdRoutine elbowSysId;

    private final Alert disconnectedAlert =
            new Alert(
                    "doublearm-disconnected",
                    "Double arm motor or CANcoder disconnected.",
                    Alert.Level.HIGH);
    private final Alert jammedAlert =
            new Alert(
                    "doublearm-jammed",
                    "Double arm jammed. Set a new goal to retry.",
                    Alert.Level.HIGH);
    private final Alert unreachableAlert =
            new Alert(
                    "doublearm-unreachable",
                    "Double arm goal is out of reach; holding last target.",
                    Alert.Level.MEDIUM);

    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Feet.of(8), Feet.of(7));
    private final LoggedMechanismLigament2d targetShoulderLigament;
    private final LoggedMechanismLigament2d targetElbowLigament;
    private final LoggedMechanismLigament2d measuredShoulderLigament;
    private final LoggedMechanismLigament2d measuredElbowLigament;

    // STATE

    private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
    private final StallDetector shoulderJamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
    private final StallDetector elbowJamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
    private final Timer stateTimer = new Timer();

    @AutoLogOutput(key = "DoubleArm/State")
    private State state = State.DISABLED;

    @AutoLogOutput(key = "DoubleArm/Goal")
    private Goal goal = Goal.STOW;

    @AutoLogOutput(key = "DoubleArm/TargetShoulder")
    private Angle targetShoulder = Goal.STOW.joints.shoulder();

    @AutoLogOutput(key = "DoubleArm/TargetElbow")
    private Angle targetElbow = Goal.STOW.joints.elbow();

    private Goal previousGoal = Goal.STOW;
    private Supplier<Translation2d> trackingSupplier =
            () -> new Translation2d(Inches.of(30), Inches.zero());
    private JointAngles lastTarget = Goal.STOW.joints;

    // After SysId, hold the pose we stopped at until we request another goal.
    private JointAngles heldTarget = null;

    @AutoLogOutput(key = "DoubleArm/Unreachable")
    private boolean unreachable = false;

    private boolean jammed = false;

    @AutoLogOutput(key = "DoubleArm/AtGoal")
    private boolean atGoal = false;

    private Joint sysIdJoint = null;
    private JointAngles sysIdHold = null;

    // CONSTRUCTION

    /** In replay, AdvantageKit supplies the sensor readings we recorded on the robot. */
    public static DoubleArm create(Mode mode) {
        return switch (mode) {
            case REAL -> new DoubleArm(new DoubleArmIOTalonFX());
            case SIM -> new DoubleArm(new DoubleArmIOSim());
            case REPLAY -> new DoubleArm(new DoubleArmIO() {});
        };
    }

    public DoubleArm(DoubleArmIO io) {
        this.io = io;
        shoulderSysId =
                new SysIdRoutine(
                        "DoubleArm/Shoulder",
                        this,
                        voltage -> runSysIdVoltage(Joint.SHOULDER, voltage),
                        this::endSysId,
                        direction -> atSysIdLimit(Joint.SHOULDER, direction),
                        SYSID_CONFIG);
        elbowSysId =
                new SysIdRoutine(
                        "DoubleArm/Elbow",
                        this,
                        voltage -> runSysIdVoltage(Joint.ELBOW, voltage),
                        this::endSysId,
                        direction -> atSysIdLimit(Joint.ELBOW, direction),
                        SYSID_CONFIG);

        mechanism
                .getRoot("ShoulderBase", Feet.of(4), Inches.of(6))
                .append(
                        new LoggedMechanismLigament2d(
                                "Pedestal",
                                Inches.of(16),
                                Degrees.of(90),
                                6,
                                new Color8Bit(Color.DARK_GRAY)));
        var shoulderRoot = mechanism.getRoot("ShoulderPivot", Feet.of(4), Inches.of(22));
        targetShoulderLigament =
                shoulderRoot.append(
                        new LoggedMechanismLigament2d(
                                "TargetShoulder",
                                SHOULDER_LENGTH,
                                Goal.STOW.joints.shoulder(),
                                3,
                                new Color8Bit(Color.DARK_GRAY)));
        targetElbowLigament =
                targetShoulderLigament.append(
                        new LoggedMechanismLigament2d(
                                "TargetElbow",
                                ELBOW_LENGTH,
                                Goal.STOW.joints.elbow(),
                                3,
                                new Color8Bit(Color.DARK_GRAY)));
        measuredShoulderLigament =
                shoulderRoot.append(
                        new LoggedMechanismLigament2d(
                                "MeasuredShoulder",
                                SHOULDER_LENGTH,
                                SIM_STARTING_SHOULDER,
                                7,
                                new Color8Bit(Color.FIRST_BLUE)));
        measuredElbowLigament =
                measuredShoulderLigament.append(
                        new LoggedMechanismLigament2d(
                                "MeasuredElbow",
                                ELBOW_LENGTH,
                                SIM_STARTING_ELBOW,
                                5,
                                new Color8Bit(Color.CYAN)));

        stateTimer.start();
        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    // BINDINGS

    /** Press once to move the arm to a pose and stay there. */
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
        if (goal != target || heldTarget != null || jammed) {
            goal = target;
            heldTarget = null;
            jammed = false;
            atGoal = false;
            atGoalDebouncer.calculate(false);

            if (state == State.MOVING) {
                stateTimer.restart();
            }
        }
    }

    /** End-effector point followed while the goal is TRACKING. */
    public void setTrackingSupplier(Supplier<Translation2d> supplier) {
        trackingSupplier = supplier;
    }

    public Goal getGoal() {
        return goal;
    }

    public State getState() {
        return state;
    }

    /** True once both joints have settled at the current goal. */
    public boolean atGoal() {
        return atGoal;
    }

    public JointAngles getAngles() {
        return new JointAngles(inputs.shoulderPosition, inputs.elbowPosition);
    }

    @AutoLogOutput(key = "DoubleArm/EndEffector")
    public Translation2d getEndEffector() {
        return kinematics.forward(getAngles());
    }

    public SysIdRoutine getShoulderSysIdRoutine() {
        return shoulderSysId;
    }

    public SysIdRoutine getElbowSysIdRoutine() {
        return elbowSysId;
    }

    // COMMANDS

    /**
     * Wait for both joints to reach the goal. Check atGoal() before scoring since a fault ends it
     * too.
     */
    public Command goTo(Goal target) {
        return run(coroutine -> {
                    setGoal(target);
                    coroutine.waitUntil(() -> atGoal() || jammed || state == State.FAULT);
                })
                .named("DoubleArm GoTo " + target);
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
                .named("DoubleArm Hold " + target);
    }

    /**
     * Full SysId for the shoulder while the elbow holds, then the elbow while the shoulder holds.
     */
    public Command sysIdAll() {
        return Command.sequence(shoulderSysId.all(), elbowSysId.all()).named("DoubleArm SysId All");
    }

    // STATE MACHINE

    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("DoubleArm", inputs);

        var target = resolveTarget();
        targetShoulder = target.shoulder();
        targetElbow = target.elbow();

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

    private boolean isConnected() {
        return inputs.shoulderConnected
                && inputs.shoulderEncoderConnected
                && inputs.elbowConnected
                && inputs.elbowEncoderConnected;
    }

    private void updateDetectors() {
        if (RobotState.isDisabled() || !isConnected()) {
            shoulderJamDetector.reset();
            elbowJamDetector.reset();
            return;
        }

        // Acceleration draws high current too, so we also check that the joint is barely moving.
        if (state == State.MOVING) {
            var shoulderStalled =
                    shoulderJamDetector.update(
                            inputs.shoulderStatorCurrent,
                            inputs.shoulderVelocity.abs(DegreesPerSecond)
                                    < STALL_VELOCITY.in(DegreesPerSecond));
            var elbowStalled =
                    elbowJamDetector.update(
                            inputs.elbowStatorCurrent,
                            inputs.elbowVelocity.abs(DegreesPerSecond)
                                    < STALL_VELOCITY.in(DegreesPerSecond));
            var timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
            if (shoulderStalled || elbowStalled || timedOut) {
                jammed = true;
            }
        } else {
            shoulderJamDetector.reset();
            elbowJamDetector.reset();
        }
    }

    private State nextState(JointAngles target) {
        if (!isConnected()) {
            return State.FAULT;
        }
        if (RobotState.isDisabled()) {
            return State.DISABLED;
        }
        if (sysIdJoint != null) {
            return State.SYSID;
        }
        if (jammed) {
            return State.JAMMED;
        }
        var inTolerance =
                inputs.shoulderPosition.isNear(target.shoulder(), TOLERANCE)
                        && inputs.elbowPosition.isNear(target.elbow(), TOLERANCE);
        return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
    }

    private void applyOutput(JointAngles target) {
        switch (state) {
            case DISABLED, FAULT, JAMMED -> io.stop();
            case MOVING, AT_GOAL -> {
                var ff = gravityFeedforward();
                io.setShoulderPosition(target.shoulder(), ff.shoulder());
                io.setElbowPosition(target.elbow(), ff.elbow());
            }
            case SYSID -> {
                // The SysId command drives the joint under test while we hold the other one steady.
                var ff = gravityFeedforward();
                if (sysIdJoint == Joint.SHOULDER) {
                    io.setElbowPosition(sysIdHold.elbow(), ff.elbow());
                } else {
                    io.setShoulderPosition(sysIdHold.shoulder(), ff.shoulder());
                }
            }
        }
    }

    private JointVoltages gravityFeedforward() {
        return dynamics.gravityFeedforward(inputs.shoulderPosition, inputs.elbowPosition);
    }

    // Keep the last reachable target if a Cartesian goal falls outside our reach envelope.
    private JointAngles resolveTarget() {
        Optional<JointAngles> resolved;
        if (heldTarget != null) {
            resolved = Optional.of(heldTarget);
        } else if (goal.joints != null) {
            resolved = Optional.of(goal.joints);
        } else if (goal.point != null) {
            resolved = kinematics.inverse(goal.point);
        } else {
            resolved = kinematics.inverse(trackingSupplier.get());
        }
        unreachable = resolved.isEmpty();
        resolved.ifPresent(joints -> lastTarget = clamp(joints));
        return lastTarget;
    }

    private static JointAngles clamp(JointAngles joints) {
        return new JointAngles(
                clamp(joints.shoulder(), SHOULDER_MIN, SHOULDER_MAX),
                clamp(joints.elbow(), ELBOW_MIN, ELBOW_MAX));
    }

    private static Angle clamp(Angle angle, Angle min, Angle max) {
        return Degrees.of(Math.clamp(angle.in(Degrees), min.in(Degrees), max.in(Degrees)));
    }

    // TELEMETRY

    private void updateTelemetry() {
        targetShoulderLigament.setAngle(targetShoulder);
        targetElbowLigament.setAngle(targetElbow);
        measuredShoulderLigament.setAngle(inputs.shoulderPosition);
        measuredElbowLigament.setAngle(inputs.elbowPosition);
        disconnectedAlert.set(state == State.FAULT);
        jammedAlert.set(state == State.JAMMED);
        unreachableAlert.set(unreachable);
        Mechanism2dCompat.recordOutput("DoubleArm/Mechanism2d", mechanism);
    }

    // SYSID

    private void runSysIdVoltage(Joint joint, Voltage voltage) {
        if (state == State.FAULT || RobotState.isDisabled()) {
            io.stop();
            return;
        }
        if (sysIdJoint == null) {
            sysIdJoint = joint;
            sysIdHold = getAngles();
        }
        if (joint == Joint.SHOULDER) {
            io.setShoulderVoltage(voltage);
        } else {
            io.setElbowVoltage(voltage);
        }
    }

    private void endSysId() {
        if (sysIdJoint != null) {
            sysIdJoint = null;
            heldTarget = getAngles();
        }
        io.stop();
    }

    private boolean atSysIdLimit(Joint joint, Direction direction) {
        if (jammed || state == State.FAULT || RobotState.isDisabled()) {
            return true;
        }
        var position = joint == Joint.SHOULDER ? inputs.shoulderPosition : inputs.elbowPosition;
        var min = joint == Joint.SHOULDER ? SHOULDER_MIN : ELBOW_MIN;
        var max = joint == Joint.SHOULDER ? SHOULDER_MAX : ELBOW_MAX;
        return direction == Direction.FORWARD
                ? position.gte(max.minus(SYSID_LIMIT_MARGIN))
                : position.lte(min.plus(SYSID_LIMIT_MARGIN));
    }
}
