package frc.robot.subsystems.pivotElevatorSubsystem;

import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Geometry.*;
import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Homing.*;
import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Motion.*;
import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Simulation.*;
import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.SysId.*;
import static org.wpilib.units.Units.*;

import frc.robot.Constants.Mode;
import frc.robot.lib.Mechanism2dCompat;
import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorKinematics.JointPose;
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
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * We scored on L1 through L3 with a pivot arm in 2025. Here we're trying a belt-driven elevator
 * that can also pivot. Before a big swing we pull the carriage in and tuck the wrist so we don't
 * swing the whole thing out past the bumpers.
 */
public class PivotElevator implements Mechanism {
    // GOALS AND STATES

    /** Named poses. Cartesian goals give the wrist axis point and end-effector angle. */
    public enum Goal {
        STOW(new JointPose(Degrees.of(85), Feet.zero(), Degrees.zero())),
        CORAL_STATION(new JointPose(Degrees.of(60), Inches.of(2), Degrees.of(-30))),
        GROUND_INTAKE(new JointPose(Degrees.zero(), Inches.of(14), Degrees.of(-45))),
        L1(new JointPose(Degrees.of(30), Feet.zero(), Degrees.of(-30))),
        L2(new JointPose(Degrees.of(85), Inches.of(4), Degrees.of(-110))),
        L3(new JointPose(Degrees.of(85), Inches.of(18), Degrees.of(-110))),
        L4(new JointPose(Degrees.of(88), Inches.of(40), Degrees.of(-115))),
        LOWER_ALGAE(new JointPose(Degrees.of(80), Inches.of(12), Degrees.of(-80))),
        UPPER_ALGAE(new JointPose(Degrees.of(82), Inches.of(26), Degrees.of(-80))),
        /**
         * Cartesian example: wrist axis 30 in forward, 2 in below the pivot, end effector at -10°.
         */
        PROCESSOR(new Translation2d(Inches.of(30), Inches.of(-2)), Degrees.of(-10)),
        BARGE(new JointPose(Degrees.of(95), Feet.of(4), Degrees.of(-35))),
        /** Follows the point and angle from {@link #setTrackingSupplier}. */
        TRACKING();

        private final JointPose pose;
        private final Translation2d point;
        private final Angle endEffectorAngle;

        Goal(JointPose pose) {
            this.pose = pose;
            this.point = null;
            this.endEffectorAngle = null;
        }

        Goal(Translation2d point, Angle endEffectorAngle) {
            this.pose = null;
            this.point = point;
            this.endEffectorAngle = endEffectorAngle;
        }

        Goal() {
            this.pose = null;
            this.point = null;
            this.endEffectorAngle = null;
        }
    }

    public enum State {
        DISABLED,
        FAULT,
        HOMING,
        MOVING,
        RETRACTING,
        SWINGING,
        EXTENDING,
        AT_GOAL,
        JAMMED,
        SYSID
    }

    private enum Joint {
        PIVOT,
        TELESCOPE,
        WRIST
    }

    // HARDWARE AND LOGGING

    private final PivotElevatorIO io;
    private final PivotElevatorIOInputsAutoLogged inputs = new PivotElevatorIOInputsAutoLogged();
    private final PivotElevatorKinematics kinematics =
            new PivotElevatorKinematics(
                    RETRACTED_LENGTH,
                    MAX_EXTENSION,
                    MAX_HEIGHT,
                    MAX_REACH,
                    PIVOT_MIN,
                    PIVOT_MAX,
                    WRIST_MIN,
                    WRIST_MAX);
    private final PivotElevatorDynamics dynamics = new PivotElevatorDynamics();
    private final SysIdRoutine pivotSysId;
    private final SysIdRoutine telescopeSysId;
    private final SysIdRoutine wristSysId;

    private final Alert disconnectedAlert =
            new Alert(
                    "pivotelevator-disconnected",
                    "Pivot elevator motor or CANcoder disconnected.",
                    Alert.Level.HIGH);
    private final Alert jammedAlert =
            new Alert(
                    "pivotelevator-jammed",
                    "Pivot elevator jammed or failed to home. Set a new goal or rehome.",
                    Alert.Level.HIGH);
    private final Alert unreachableAlert =
            new Alert(
                    "pivotelevator-unreachable",
                    "Pivot elevator goal is out of reach; holding last target.",
                    Alert.Level.MEDIUM);

    // Side-profile stick visualization in AdvantageScope (compare measured colors against gray
    // target).
    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Feet.of(8), Feet.of(8));
    private final LoggedMechanismLigament2d targetPivotLigament;
    private final LoggedMechanismLigament2d targetTelescopeLigament;
    private final LoggedMechanismLigament2d targetWristLigament;
    private final LoggedMechanismLigament2d measuredPivotLigament;
    private final LoggedMechanismLigament2d measuredTelescopeLigament;
    private final LoggedMechanismLigament2d measuredWristLigament;

    // STATE

    private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
    private final StallDetector homingDetector = new StallDetector(HOMING_CURRENT, HOMING_DEBOUNCE);
    private final StallDetector pivotJamDetector =
            new StallDetector(PIVOT_JAM_CURRENT, JAM_DEBOUNCE);
    private final StallDetector telescopeJamDetector =
            new StallDetector(TELESCOPE_JAM_CURRENT, JAM_DEBOUNCE);
    private final StallDetector wristJamDetector =
            new StallDetector(WRIST_JAM_CURRENT, JAM_DEBOUNCE);
    private final Timer stateTimer = new Timer();

    @AutoLogOutput(key = "PivotElevator/State")
    private State state = State.DISABLED;

    @AutoLogOutput(key = "PivotElevator/Goal")
    private Goal goal = Goal.STOW;

    @AutoLogOutput(key = "PivotElevator/TargetPivot")
    private Angle targetPivot = Goal.STOW.pose.pivot();

    @AutoLogOutput(key = "PivotElevator/TargetExtension")
    private Distance targetExtension = Goal.STOW.pose.extension();

    @AutoLogOutput(key = "PivotElevator/TargetWrist")
    private Angle targetWrist = Goal.STOW.pose.wrist();

    private Goal previousGoal = Goal.STOW;
    private Supplier<Translation2d> trackingPoint =
            () -> new Translation2d(Inches.of(30), Inches.zero());
    private Supplier<Angle> trackingAngle = Degrees::zero;
    private JointPose lastTarget = Goal.STOW.pose;

    // After SysId, hold the pose we stopped at until we request another goal.
    private JointPose heldTarget = null;
    private JointPose holdPose = Goal.STOW.pose;

    @AutoLogOutput(key = "PivotElevator/Unreachable")
    private boolean unreachable = false;

    @AutoLogOutput(key = "PivotElevator/Homed")
    private boolean homed = false;

    private boolean jammed = false;

    @AutoLogOutput(key = "PivotElevator/AtGoal")
    private boolean atGoal = false;

    private Joint sysIdJoint = null;
    private JointPose sysIdHold = Goal.STOW.pose;

    // CONSTRUCTION

    /** In replay, AdvantageKit supplies the sensor readings we recorded on the robot. */
    public static PivotElevator create(Mode mode) {
        return switch (mode) {
            case REAL -> new PivotElevator(new PivotElevatorIOTalonFX());
            case SIM -> new PivotElevator(new PivotElevatorIOSim());
            case REPLAY -> new PivotElevator(new PivotElevatorIO() {});
        };
    }

    public PivotElevator(PivotElevatorIO io) {
        this.io = io;
        pivotSysId =
                new SysIdRoutine(
                        "PivotElevator/Pivot",
                        this,
                        voltage -> runSysIdVoltage(Joint.PIVOT, voltage),
                        this::endSysId,
                        direction -> atSysIdLimit(Joint.PIVOT, direction),
                        PIVOT_SYSID);
        telescopeSysId =
                new SysIdRoutine(
                        "PivotElevator/Telescope",
                        this,
                        voltage -> runSysIdVoltage(Joint.TELESCOPE, voltage),
                        this::endSysId,
                        direction -> atSysIdLimit(Joint.TELESCOPE, direction),
                        TELESCOPE_SYSID);
        wristSysId =
                new SysIdRoutine(
                        "PivotElevator/Wrist",
                        this,
                        voltage -> runSysIdVoltage(Joint.WRIST, voltage),
                        this::endSysId,
                        direction -> atSysIdLimit(Joint.WRIST, direction),
                        WRIST_SYSID);

        mechanism
                .getRoot("PivotBase", Feet.of(4), Inches.of(6))
                .append(
                        new LoggedMechanismLigament2d(
                                "Stanchion",
                                Inches.of(8),
                                Degrees.of(90),
                                6,
                                new Color8Bit(Color.DARK_GRAY)));
        var pivotRoot = mechanism.getRoot("PivotAxis", Feet.of(4), Inches.of(14));
        targetPivotLigament =
                pivotRoot.append(
                        new LoggedMechanismLigament2d(
                                "TargetBase",
                                RETRACTED_LENGTH,
                                Goal.STOW.pose.pivot(),
                                3,
                                new Color8Bit(Color.DARK_GRAY)));
        targetTelescopeLigament =
                targetPivotLigament.append(
                        new LoggedMechanismLigament2d(
                                "TargetTelescope",
                                Feet.zero(),
                                Degrees.zero(),
                                3,
                                new Color8Bit(Color.DARK_GRAY)));
        targetWristLigament =
                targetTelescopeLigament.append(
                        new LoggedMechanismLigament2d(
                                "TargetWrist",
                                Inches.of(12),
                                Goal.STOW.pose.wrist(),
                                3,
                                new Color8Bit(Color.DARK_GRAY)));
        measuredPivotLigament =
                pivotRoot.append(
                        new LoggedMechanismLigament2d(
                                "MeasuredBase",
                                RETRACTED_LENGTH,
                                SIM_STARTING_PIVOT,
                                7,
                                new Color8Bit(Color.FIRST_BLUE)));
        measuredTelescopeLigament =
                measuredPivotLigament.append(
                        new LoggedMechanismLigament2d(
                                "MeasuredTelescope",
                                Feet.zero(),
                                Degrees.zero(),
                                5,
                                new Color8Bit(Color.CYAN)));
        measuredWristLigament =
                measuredTelescopeLigament.append(
                        new LoggedMechanismLigament2d(
                                "MeasuredWrist",
                                Inches.of(12),
                                SIM_STARTING_WRIST,
                                5,
                                new Color8Bit(Color.DARK_ORANGE)));

        stateTimer.start();
        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    // BINDINGS

    /** Press once to move to a pose and stay there. */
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

            // Changing scoring levels shouldn't give us more time to find the hardstop.
            if (isMovingState(state)) {
                stateTimer.restart();
            }
        }
    }

    /** Wrist-axis point and end-effector angle followed while the goal is TRACKING. */
    public void setTrackingSupplier(
            Supplier<Translation2d> wristPoint, Supplier<Angle> endEffector) {
        trackingPoint = wristPoint;
        trackingAngle = endEffector;
    }

    public Goal getGoal() {
        return goal;
    }

    public State getState() {
        return state;
    }

    /** True once all three joints have settled at the current goal. */
    public boolean atGoal() {
        return atGoal;
    }

    public JointPose getPose() {
        return new JointPose(inputs.pivotPosition, inputs.telescopePosition, inputs.wristPosition);
    }

    @AutoLogOutput(key = "PivotElevator/WristPoint")
    public Translation2d getWristPoint() {
        return kinematics.wristPoint(getPose());
    }

    /** Envelope limit at the current pivot angle. */
    @AutoLogOutput(key = "PivotElevator/MaxExtension")
    public Distance getMaxExtension() {
        return kinematics.maxExtension(inputs.pivotPosition);
    }

    public SysIdRoutine getPivotSysIdRoutine() {
        return pivotSysId;
    }

    public SysIdRoutine getTelescopeSysIdRoutine() {
        return telescopeSysId;
    }

    public SysIdRoutine getWristSysIdRoutine() {
        return wristSysId;
    }

    // COMMANDS

    /** Wait for the move to finish. Check atGoal() before scoring since a fault ends it too. */
    public Command goTo(Goal target) {
        return run(coroutine -> {
                    setGoal(target);
                    coroutine.waitUntil(() -> atGoal() || jammed || state == State.FAULT);
                })
                .named("PivotElevator GoTo " + target);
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
                .named("PivotElevator Hold " + target);
    }

    /** Retract the telescope to find zero again, then resume the requested goal. */
    public Command rehome() {
        return run(coroutine -> {
                    homed = false;
                    atGoal = false;
                    jammed = false;
                    coroutine.waitUntil(() -> homed || jammed || state == State.FAULT);
                })
                .named("PivotElevator Rehome");
    }

    /** Full SysId for the pivot, then the telescope, then the wrist (holding the other joints). */
    public Command sysIdAll() {
        return Command.sequence(pivotSysId.all(), telescopeSysId.all(), wristSysId.all())
                .named("PivotElevator SysId All");
    }

    // STATE MACHINE

    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("PivotElevator", inputs);

        var target = resolveTarget();
        targetPivot = target.pivot();
        targetExtension = target.extension();
        targetWrist = target.wrist();

        updateDetectors();
        var next = nextState(target);
        if (next != State.MOVING && next != State.EXTENDING && next != State.AT_GOAL) {
            atGoalDebouncer.calculate(false);
        }
        if (next != state) {
            if (next == State.HOMING || next == State.RETRACTING) {
                holdPose = getPose();
            }
            state = next;
            stateTimer.restart();
        }

        atGoal = state == State.AT_GOAL;
        applyOutput(target);
        updateTelemetry(target);
    }

    private boolean isConnected() {
        return inputs.pivotLeaderConnected
                && inputs.pivotFollowerConnected
                && inputs.pivotEncoderConnected
                && inputs.telescopeLeaderConnected
                && inputs.telescopeFollowerConnected
                && inputs.wristConnected
                && inputs.wristEncoderConnected;
    }

    private static boolean isMovingState(State s) {
        return s == State.MOVING
                || s == State.RETRACTING
                || s == State.SWINGING
                || s == State.EXTENDING;
    }

    private void updateDetectors() {
        if (inputs.telescopeReset) {
            homed = false;
        }
        if (RobotState.isDisabled() || !isConnected() || inputs.telescopeReset) {
            homingDetector.reset();
            pivotJamDetector.reset();
            telescopeJamDetector.reset();
            wristJamDetector.reset();
            return;
        }

        // Acceleration draws high current too, so we also check that the joint is barely moving.
        var telescopeSlow =
                inputs.telescopeVelocity.abs(FeetPerSecond)
                        < TELESCOPE_STALL_VELOCITY.in(FeetPerSecond);

        // A stall at the bottom is how we zero the telescope. On the way to a goal it's a jam.
        if (state == State.HOMING) {
            if (stateTimer.hasElapsed(HOMING_TIMEOUT)) {
                jammed = true;
            } else if (homingDetector.update(inputs.telescopeStatorCurrent, telescopeSlow)) {
                homed = io.resetTelescopePosition(MIN_EXTENSION);
            }
        } else {
            homingDetector.reset();
        }

        if (isMovingState(state)) {
            var pivotStalled =
                    pivotJamDetector.update(
                            inputs.pivotStatorCurrent,
                            inputs.pivotVelocity.abs(DegreesPerSecond)
                                    < PIVOT_STALL_VELOCITY.in(DegreesPerSecond));
            var telescopeStalled =
                    telescopeJamDetector.update(inputs.telescopeStatorCurrent, telescopeSlow);
            var wristStalled =
                    wristJamDetector.update(
                            inputs.wristStatorCurrent,
                            inputs.wristVelocity.abs(DegreesPerSecond)
                                    < WRIST_STALL_VELOCITY.in(DegreesPerSecond));
            var timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
            if (pivotStalled || telescopeStalled || wristStalled || timedOut) {
                jammed = true;
            }
        } else {
            pivotJamDetector.reset();
            telescopeJamDetector.reset();
            wristJamDetector.reset();
        }
    }

    private State nextState(JointPose target) {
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
        // We can ask for L4 as soon as we enable. We still have to zero the telescope first.
        if (!homed) {
            return State.HOMING;
        }

        var pivotError = Math.abs(target.pivot().in(Degrees) - inputs.pivotPosition.in(Degrees));
        switch (state) {
            case RETRACTING -> {
                var retracted =
                        inputs.telescopePosition.lte(
                                safeExtension(target).plus(TELESCOPE_TOLERANCE));
                var wristTucked = inputs.wristPosition.isNear(WRIST_TUCK, WRIST_TOLERANCE);
                return retracted && wristTucked ? State.SWINGING : State.RETRACTING;
            }
            case SWINGING -> {
                return pivotError <= PIVOT_TOLERANCE.in(Degrees) ? State.EXTENDING : State.SWINGING;
            }
            default -> {
                // Big pivot moves pull the telescope in first so we don't swing a long lever arm.
                if (pivotError > SWING_THRESHOLD.in(Degrees)) {
                    return State.RETRACTING;
                }
            }
        }

        var inTolerance =
                inputs.pivotPosition.isNear(target.pivot(), PIVOT_TOLERANCE)
                        && inputs.telescopePosition.isNear(
                                commandedExtension(target), TELESCOPE_TOLERANCE)
                        && inputs.wristPosition.isNear(target.wrist(), WRIST_TOLERANCE);
        var moving = state == State.EXTENDING ? State.EXTENDING : State.MOVING;
        return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : moving;
    }

    private void applyOutput(JointPose target) {
        var ff =
                dynamics.gravityFeedforward(
                        inputs.pivotPosition, inputs.telescopePosition, inputs.wristPosition);
        switch (state) {
            case DISABLED, FAULT, JAMMED -> io.stop();
            case HOMING -> {
                io.setPivotPosition(holdPose.pivot(), ff.pivot());
                io.setWristPosition(holdPose.wrist(), ff.wrist());
                io.setTelescopeVoltage(HOMING_VOLTAGE, true);
            }
            case RETRACTING -> {
                io.setPivotPosition(holdPose.pivot(), ff.pivot());
                io.setTelescopePosition(safeExtension(target), ff.telescope());
                io.setWristPosition(WRIST_TUCK, ff.wrist());
            }
            case SWINGING -> {
                io.setPivotPosition(target.pivot(), ff.pivot());
                io.setTelescopePosition(safeExtension(target), ff.telescope());
                io.setWristPosition(WRIST_TUCK, ff.wrist());
            }
            case MOVING, EXTENDING, AT_GOAL -> {
                io.setPivotPosition(target.pivot(), ff.pivot());
                io.setTelescopePosition(commandedExtension(target), ff.telescope());
                io.setWristPosition(target.wrist(), ff.wrist());
            }
            case SYSID -> {
                // The SysId command drives the joint under test while we hold the other two steady.
                if (sysIdJoint != Joint.PIVOT) {
                    io.setPivotPosition(sysIdHold.pivot(), ff.pivot());
                }
                if (sysIdJoint != Joint.TELESCOPE) {
                    io.setTelescopePosition(sysIdHold.extension(), ff.telescope());
                }
                if (sysIdJoint != Joint.WRIST) {
                    io.setWristPosition(sysIdHold.wrist(), ff.wrist());
                }
            }
        }
    }

    // Tightest envelope limit across the pivot arc from where we are to where we're going.
    private Distance envelope(JointPose target) {
        return kinematics.maxExtensionAcross(inputs.pivotPosition, target.pivot());
    }

    private Distance commandedExtension(JointPose target) {
        return Feet.of(Math.min(target.extension().in(Feet), envelope(target).in(Feet)));
    }

    private Distance safeExtension(JointPose target) {
        return Feet.of(Math.min(SAFE_EXTENSION.in(Feet), envelope(target).in(Feet)));
    }

    // Keep the last reachable target if a Cartesian goal falls outside our reach envelope.
    private JointPose resolveTarget() {
        Optional<JointPose> resolved;
        if (heldTarget != null) {
            resolved = Optional.of(heldTarget);
        } else if (goal.pose != null) {
            resolved = Optional.of(goal.pose);
        } else if (goal.point != null) {
            resolved = kinematics.inverse(goal.point, goal.endEffectorAngle);
        } else {
            resolved = kinematics.inverse(trackingPoint.get(), trackingAngle.get());
        }
        unreachable = resolved.isEmpty();
        resolved.ifPresent(pose -> lastTarget = clamp(pose));
        return lastTarget;
    }

    private static JointPose clamp(JointPose pose) {
        return new JointPose(
                Degrees.of(
                        Math.clamp(
                                pose.pivot().in(Degrees),
                                PIVOT_MIN.in(Degrees),
                                PIVOT_MAX.in(Degrees))),
                Feet.of(
                        Math.clamp(
                                pose.extension().in(Feet),
                                MIN_EXTENSION.in(Feet),
                                MAX_EXTENSION.in(Feet))),
                Degrees.of(
                        Math.clamp(
                                pose.wrist().in(Degrees),
                                WRIST_MIN.in(Degrees),
                                WRIST_MAX.in(Degrees))));
    }

    // TELEMETRY

    private void updateTelemetry(JointPose target) {
        targetPivotLigament.setAngle(target.pivot());
        targetTelescopeLigament.setLength(commandedExtension(target));
        targetWristLigament.setAngle(target.wrist());
        measuredPivotLigament.setAngle(inputs.pivotPosition);
        measuredTelescopeLigament.setLength(inputs.telescopePosition);
        measuredWristLigament.setAngle(inputs.wristPosition);
        disconnectedAlert.set(state == State.FAULT);
        jammedAlert.set(state == State.JAMMED);
        unreachableAlert.set(unreachable);
        Mechanism2dCompat.recordOutput("PivotElevator/Mechanism2d", mechanism);
    }

    // SYSID

    private void runSysIdVoltage(Joint joint, Voltage voltage) {
        if (state == State.FAULT || RobotState.isDisabled()) {
            io.stop();
            return;
        }
        if (sysIdJoint == null) {
            sysIdJoint = joint;
            sysIdHold = getPose();
        }
        switch (joint) {
            case PIVOT -> io.setPivotVoltage(voltage);
            case TELESCOPE -> io.setTelescopeVoltage(voltage, false);
            case WRIST -> io.setWristVoltage(voltage);
        }
    }

    private void endSysId() {
        if (sysIdJoint != null) {
            sysIdJoint = null;
            heldTarget = getPose();
        }
        io.stop();
    }

    private boolean atSysIdLimit(Joint joint, Direction direction) {
        if (!homed || jammed || state == State.FAULT || RobotState.isDisabled()) {
            return true;
        }
        var forward = direction == Direction.FORWARD;
        return switch (joint) {
            case PIVOT ->
                    forward
                            ? inputs.pivotPosition.gte(PIVOT_MAX.minus(PIVOT_SYSID_MARGIN))
                            : inputs.pivotPosition.lte(PIVOT_MIN.plus(PIVOT_SYSID_MARGIN));
            case TELESCOPE ->
                    forward
                            ? inputs.telescopePosition.gte(
                                    getMaxExtension().minus(TELESCOPE_SYSID_MARGIN))
                            : inputs.telescopePosition.lte(
                                    MIN_EXTENSION.plus(TELESCOPE_SYSID_MARGIN));
            case WRIST ->
                    forward
                            ? inputs.wristPosition.gte(WRIST_MAX.minus(WRIST_SYSID_MARGIN))
                            : inputs.wristPosition.lte(WRIST_MIN.plus(WRIST_SYSID_MARGIN));
        };
    }
}
