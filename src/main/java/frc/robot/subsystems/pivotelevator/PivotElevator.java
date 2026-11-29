package frc.robot.subsystems.pivotelevator;

import static frc.robot.subsystems.pivotelevator.PivotElevatorConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.Mechanism2dCompat;
import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import frc.robot.subsystems.pivotelevator.PivotElevatorDynamics.JointVoltages;
import frc.robot.subsystems.pivotelevator.PivotElevatorKinematics.JointPose;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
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
 * 2025 Reefscape-style pivoting elevator (pivot + telescope + wrist, 2910 2025 style) driven by its
 * own state machine.
 *
 * <ul>
 *   <li>{@code DISABLED} / {@code FAULT}: neutral.
 *   <li>{@code HOMING}: the telescope retracts into its hardstop until it stalls, then zeroes;
 *       pivot and wrist hold where they were.
 *   <li>{@code MOVING}: all joints move together (pivot change within {@code SWING_THRESHOLD}).
 *   <li>{@code RETRACTING} → {@code SWINGING} → {@code EXTENDING}: a big pivot swing first pulls
 *       the telescope in and tucks the wrist, then swings, then extends to the goal.
 *   <li>{@code AT_GOAL}: all three joints in tolerance.
 *   <li>{@code JAMMED}: a joint stalled or a sub-state timed out; neutral until a new goal.
 *   <li>{@code SYSID}: one joint runs a SysId test while the others hold.
 * </ul>
 *
 * <p>Extension is always clamped to the envelope (height and reach limits) at both the current and
 * the target pivot angle. Gravity feedforward for all joints comes from {@link
 * PivotElevatorDynamics} using the measured joint positions.
 */
public class PivotElevator implements Mechanism {
  /** Named poses. Cartesian goals give the wrist axis point and the end-effector angle. */
  public enum Goal {
    STOW(new JointPose(Degrees.of(85.0), Inches.of(0.0), Degrees.of(0.0))),
    CORAL_STATION(new JointPose(Degrees.of(60.0), Inches.of(2.0), Degrees.of(-30.0))),
    GROUND_INTAKE(new JointPose(Degrees.of(0.0), Inches.of(14.0), Degrees.of(-45.0))),
    L1(new JointPose(Degrees.of(30.0), Inches.of(0.0), Degrees.of(-30.0))),
    L2(new JointPose(Degrees.of(85.0), Inches.of(4.0), Degrees.of(-110.0))),
    L3(new JointPose(Degrees.of(85.0), Inches.of(18.0), Degrees.of(-110.0))),
    L4(new JointPose(Degrees.of(88.0), Inches.of(40.0), Degrees.of(-115.0))),
    LOWER_ALGAE(new JointPose(Degrees.of(80.0), Inches.of(12.0), Degrees.of(-80.0))),
    UPPER_ALGAE(new JointPose(Degrees.of(82.0), Inches.of(26.0), Degrees.of(-80.0))),
    /** Cartesian example: wrist axis 30 in forward, 2 in below the pivot, end effector at -10°. */
    PROCESSOR(new Translation2d(Inches.of(30.0), Inches.of(-2.0)), Degrees.of(-10.0)),
    BARGE(new JointPose(Degrees.of(95.0), Inches.of(48.0), Degrees.of(-35.0))),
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

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector homingDetector = new StallDetector(HOMING_CURRENT, HOMING_DEBOUNCE);
  private final StallDetector pivotJamDetector = new StallDetector(PIVOT_JAM_CURRENT, JAM_DEBOUNCE);
  private final StallDetector telescopeJamDetector =
      new StallDetector(TELESCOPE_JAM_CURRENT, JAM_DEBOUNCE);
  private final StallDetector wristJamDetector = new StallDetector(WRIST_JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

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

  // Side-profile stick visualization (XZ plane on AdvantageScope 3D Field, origin = bottom-center).
  private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Meters.of(2.5), Meters.of(2.5));
  private final LoggedMechanismLigament2d targetPivotLigament;
  private final LoggedMechanismLigament2d targetTelescopeLigament;
  private final LoggedMechanismLigament2d targetWristLigament;
  private final LoggedMechanismLigament2d measuredPivotLigament;
  private final LoggedMechanismLigament2d measuredTelescopeLigament;
  private final LoggedMechanismLigament2d measuredWristLigament;

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Supplier<Translation2d> trackingPoint =
      () -> new Translation2d(Inches.of(30.0), Inches.of(0.0));
  private Supplier<Angle> trackingAngle = () -> Degrees.of(0.0);
  private JointPose lastTarget = Goal.STOW.pose;
  private JointPose heldTarget = null;
  private JointPose holdPose = Goal.STOW.pose;
  private boolean unreachable = false;

  private boolean homed = false;
  private boolean jammed = false;
  private boolean atGoal = false;
  private Joint sysIdJoint = null;
  private JointPose sysIdHold = Goal.STOW.pose;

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
    LoggedMechanismRoot2d base = mechanism.getRoot("PivotBase", Meters.of(1.25), Meters.of(0.15));
    base.append(
        new LoggedMechanismLigament2d(
            "Stanchion", Meters.of(0.20), Degrees.of(90.0), 6.0, new Color8Bit(Color.DARK_GRAY)));
    LoggedMechanismRoot2d pivotRoot =
        mechanism.getRoot("PivotAxis", Meters.of(1.25), Meters.of(0.35));
    targetPivotLigament =
        pivotRoot.append(
            new LoggedMechanismLigament2d(
                "TargetBase",
                RETRACTED_LENGTH,
                Goal.STOW.pose.pivot(),
                3.0,
                new Color8Bit(Color.DARK_GRAY)));
    targetTelescopeLigament =
        targetPivotLigament.append(
            new LoggedMechanismLigament2d(
                "TargetTelescope",
                Meters.zero(),
                Degrees.zero(),
                3.0,
                new Color8Bit(Color.DARK_GRAY)));
    targetWristLigament =
        targetTelescopeLigament.append(
            new LoggedMechanismLigament2d(
                "TargetWrist",
                Inches.of(12.0),
                Goal.STOW.pose.wrist(),
                3.0,
                new Color8Bit(Color.DARK_GRAY)));
    measuredPivotLigament =
        pivotRoot.append(
            new LoggedMechanismLigament2d(
                "MeasuredBase",
                RETRACTED_LENGTH,
                SIM_STARTING_PIVOT,
                7.0,
                new Color8Bit(Color.FIRST_BLUE)));
    measuredTelescopeLigament =
        measuredPivotLigament.append(
            new LoggedMechanismLigament2d(
                "MeasuredTelescope",
                Meters.zero(),
                Degrees.zero(),
                5.0,
                new Color8Bit(Color.CYAN)));
    measuredWristLigament =
        measuredTelescopeLigament.append(
            new LoggedMechanismLigament2d(
                "MeasuredWrist",
                Inches.of(12.0),
                SIM_STARTING_WRIST,
                5.0,
                new Color8Bit(Color.DARK_ORANGE)));
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  // ---------------------------------------------------------------- public API

  /** Requests a goal. Also clears a jam so the mechanism retries. */
  public void setGoal(Goal newGoal) {
    if (newGoal != goal || heldTarget != null) {
      goal = newGoal;
      heldTarget = null;
      atGoal = false;
      atGoalDebouncer.calculate(false);
      stateTimer.restart();
    }
    jammed = false;
  }

  /** Wrist-axis point and end-effector angle followed while the goal is {@link Goal#TRACKING}. */
  public void setTrackingSupplier(Supplier<Translation2d> wristPoint, Supplier<Angle> endEffector) {
    trackingPoint = wristPoint;
    trackingAngle = endEffector;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean atGoal() {
    return atGoal;
  }

  public JointPose getPose() {
    return new JointPose(inputs.pivotPosition, inputs.telescopePosition, inputs.wristPosition);
  }

  public Translation2d getWristPoint() {
    return kinematics.wristPoint(getPose());
  }

  /** Envelope limit at the current pivot angle. */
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

  // ---------------------------------------------------------------- commands

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(() -> atGoal() || state == State.JAMMED || state == State.FAULT);
        })
        .named("PivotElevator GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("PivotElevator Hold " + target);
  }

  /** Re-homes the telescope and finishes when homed (or on jam/fault). */
  public Command rehome() {
    return run(coroutine -> {
          homed = false;
          jammed = false;
          coroutine.waitUntil(() -> homed || state == State.JAMMED || state == State.FAULT);
        })
        .named("PivotElevator Rehome");
  }

  /** Full SysId for the pivot, then the telescope, then the wrist. */
  public Command sysIdAll() {
    return Command.sequence(pivotSysId.all(), telescopeSysId.all(), wristSysId.all())
        .named("PivotElevator SysId All");
  }

  // ---------------------------------------------------------------- state machine

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("PivotElevator", inputs);

    JointPose target = target();
    updateDetectors();
    State next = nextState(target);
    if (next != state) {
      if (next == State.HOMING || next == State.RETRACTING) {
        holdPose = getPose();
      }
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput(target);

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
    Logger.recordOutput("PivotElevator/State", state);
    Logger.recordOutput("PivotElevator/Goal", goal);
    Logger.recordOutputMeasure("PivotElevator/TargetPivot", target.pivot());
    Logger.recordOutputMeasure("PivotElevator/TargetExtension", target.extension());
    Logger.recordOutputMeasure("PivotElevator/TargetWrist", target.wrist());
    Logger.recordOutputMeasure("PivotElevator/MaxExtension", getMaxExtension());
    Logger.recordOutput("PivotElevator/WristPoint", getWristPoint());
    Logger.recordOutput("PivotElevator/AtGoal", atGoal);
    Logger.recordOutput("PivotElevator/Homed", homed);
    Logger.recordOutput("PivotElevator/Unreachable", unreachable);
  }

  private void updateDetectors() {
    if (inputs.telescopeReset) {
      homed = false;
    }
    boolean telescopeSlow =
        inputs.telescopeVelocity.abs(MetersPerSecond)
            < TELESCOPE_STALL_VELOCITY.in(MetersPerSecond);

    if (state == State.HOMING) {
      if (homingDetector.update(inputs.telescopeStatorCurrent, telescopeSlow)) {
        if (io.resetTelescopePosition(Meters.zero())) {
          homed = true;
          homingDetector.reset();
        }
      } else if (stateTimer.hasElapsed(HOMING_TIMEOUT)) {
        jammed = true;
      }
    } else {
      homingDetector.reset();
    }

    boolean moving =
        state == State.MOVING
            || state == State.RETRACTING
            || state == State.SWINGING
            || state == State.EXTENDING;
    if (moving) {
      boolean pivotStalled =
          pivotJamDetector.update(
              inputs.pivotStatorCurrent,
              inputs.pivotVelocity.abs(RadiansPerSecond)
                  < PIVOT_STALL_VELOCITY.in(RadiansPerSecond));
      boolean telescopeStalled =
          telescopeJamDetector.update(inputs.telescopeStatorCurrent, telescopeSlow);
      boolean wristStalled =
          wristJamDetector.update(
              inputs.wristStatorCurrent,
              inputs.wristVelocity.abs(RadiansPerSecond)
                  < WRIST_STALL_VELOCITY.in(RadiansPerSecond));
      boolean timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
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
    boolean connected =
        inputs.pivotLeaderConnected
            && inputs.pivotFollowerConnected
            && inputs.pivotEncoderConnected
            && inputs.telescopeLeaderConnected
            && inputs.telescopeFollowerConnected
            && inputs.wristConnected
            && inputs.wristEncoderConnected;
    if (!connected) {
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
    if (!homed) {
      return State.HOMING;
    }

    double pivotError = Math.abs(target.pivot().in(Radians) - inputs.pivotPosition.in(Radians));
    switch (state) {
      case RETRACTING -> {
        boolean retracted =
            inputs.telescopePosition.in(Meters)
                <= safeExtension(target).in(Meters) + TELESCOPE_TOLERANCE.in(Meters);
        boolean wristTucked = inputs.wristPosition.isNear(WRIST_TUCK, WRIST_TOLERANCE);
        return retracted && wristTucked ? State.SWINGING : State.RETRACTING;
      }
      case SWINGING -> {
        return pivotError <= PIVOT_TOLERANCE.in(Radians) ? State.EXTENDING : State.SWINGING;
      }
      default -> {
        if (pivotError > SWING_THRESHOLD.in(Radians)) {
          return State.RETRACTING;
        }
      }
    }

    boolean inTolerance =
        inputs.pivotPosition.isNear(target.pivot(), PIVOT_TOLERANCE)
            && inputs.telescopePosition.isNear(commandedExtension(target), TELESCOPE_TOLERANCE)
            && inputs.wristPosition.isNear(target.wrist(), WRIST_TOLERANCE);
    State moving = state == State.EXTENDING ? State.EXTENDING : State.MOVING;
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : moving;
  }

  private void applyOutput(JointPose target) {
    JointVoltages ff =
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
        // The SysId command drives the joint under test; hold the others.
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

  /** Tightest envelope limit across the pivot arc from current to target. */
  private double envelope(JointPose target) {
    return kinematics.maxExtensionAcross(inputs.pivotPosition, target.pivot()).in(Meters);
  }

  private Distance commandedExtension(JointPose target) {
    return Meters.of(Math.min(target.extension().in(Meters), envelope(target)));
  }

  private Distance safeExtension(JointPose target) {
    return Meters.of(Math.min(SAFE_EXTENSION.in(Meters), envelope(target)));
  }

  /** Resolves the goal to clamped joints, keeping the last target if a point is unreachable. */
  private JointPose target() {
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
        Radians.of(
            Math.clamp(pose.pivot().in(Radians), PIVOT_MIN.in(Radians), PIVOT_MAX.in(Radians))),
        Meters.of(Math.clamp(pose.extension().in(Meters), 0.0, MAX_EXTENSION.in(Meters))),
        Radians.of(
            Math.clamp(pose.wrist().in(Radians), WRIST_MIN.in(Radians), WRIST_MAX.in(Radians))));
  }

  // ---------------------------------------------------------------- SysId hooks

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
    if (!homed || state == State.FAULT || RobotState.isDisabled()) {
      return true;
    }
    boolean forward = direction == Direction.FORWARD;
    return switch (joint) {
      case PIVOT -> {
        double radians = inputs.pivotPosition.in(Radians);
        double margin = PIVOT_SYSID_MARGIN.in(Radians);
        yield forward
            ? radians >= PIVOT_MAX.in(Radians) - margin
            : radians <= PIVOT_MIN.in(Radians) + margin;
      }
      case TELESCOPE -> {
        double meters = inputs.telescopePosition.in(Meters);
        double margin = TELESCOPE_SYSID_MARGIN.in(Meters);
        yield forward ? meters >= getMaxExtension().in(Meters) - margin : meters <= margin;
      }
      case WRIST -> {
        double radians = inputs.wristPosition.in(Radians);
        double margin = WRIST_SYSID_MARGIN.in(Radians);
        yield forward
            ? radians >= WRIST_MAX.in(Radians) - margin
            : radians <= WRIST_MIN.in(Radians) + margin;
      }
    };
  }
}
