package frc.robot.subsystems.doublearm;

import static frc.robot.subsystems.doublearm.DoubleArmConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.Mechanism2dCompat;
import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import frc.robot.subsystems.doublearm.DoubleArmDynamics.JointVoltages;
import frc.robot.subsystems.doublearm.DoubleArmKinematics.JointAngles;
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
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * 2023 Charged Up-style double-jointed arm driven by its own state machine.
 *
 * <p>Goals are joint angles or end-effector points (x forward, z up from the shoulder pivot) solved
 * with inverse kinematics. Gravity feedforward for both joints comes from {@link DoubleArmDynamics}
 * using the measured angles.
 *
 * <ul>
 *   <li>{@code DISABLED}: robot disabled; motors neutral.
 *   <li>{@code FAULT}: a motor or CANcoder is disconnected; motors neutral.
 *   <li>{@code MOVING} / {@code AT_GOAL}: both joints Motion Magic to the target; AT_GOAL needs
 *       both inside tolerance.
 *   <li>{@code JAMMED}: a joint stalled or a move timed out; neutral until a new goal.
 *   <li>{@code SYSID}: one joint runs a SysId test while the other holds position.
 * </ul>
 */
public class DoubleArm implements Mechanism {
  /** Named poses. Points are (x forward, z up) from the shoulder pivot. */
  public enum Goal {
    STOW(new JointAngles(Degrees.of(85.0), Degrees.of(-155.0))),
    GROUND_CUBE(new Translation2d(Inches.of(32.0), Inches.of(-20.0))),
    GROUND_CONE(new Translation2d(Inches.of(34.0), Inches.of(-18.0))),
    SUBSTATION(new Translation2d(Inches.of(28.0), Inches.of(20.0))),
    MID_CUBE(new Translation2d(Inches.of(40.0), Inches.of(5.0))),
    MID_CONE(new Translation2d(Inches.of(42.0), Inches.of(12.0))),
    HIGH_CUBE(new Translation2d(Inches.of(48.0), Inches.of(14.0))),
    HIGH_CONE(new Translation2d(Inches.of(48.0), Inches.of(24.0))),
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

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector shoulderJamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final StallDetector elbowJamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert(
          "doublearm-disconnected", "Double arm motor or CANcoder disconnected.", Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert(
          "doublearm-jammed", "Double arm jammed. Set a new goal to retry.", Alert.Level.HIGH);
  private final Alert unreachableAlert =
      new Alert(
          "doublearm-unreachable",
          "Double arm goal is out of reach; holding last target.",
          Alert.Level.MEDIUM);

  private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Meters.of(2.5), Meters.of(2.0));
  private final LoggedMechanismLigament2d targetShoulderLigament;
  private final LoggedMechanismLigament2d targetElbowLigament;
  private final LoggedMechanismLigament2d measuredShoulderLigament;
  private final LoggedMechanismLigament2d measuredElbowLigament;

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Supplier<Translation2d> trackingSupplier =
      () -> new Translation2d(Inches.of(30.0), Inches.of(0.0));
  private JointAngles lastTarget = Goal.STOW.joints;
  private JointAngles heldTarget = null;
  private boolean unreachable = false;

  private boolean jammed = false;
  private boolean atGoal = false;
  private Joint sysIdJoint = null;
  private JointAngles sysIdHold = null;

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
    LoggedMechanismRoot2d base =
        mechanism.getRoot("ShoulderBase", Meters.of(1.15), Meters.of(0.15));
    base.append(
        new LoggedMechanismLigament2d(
            "Pedestal", Meters.of(0.40), Degrees.of(90.0), 6.0, new Color8Bit(Color.DARK_GRAY)));
    LoggedMechanismRoot2d shoulderRoot =
        mechanism.getRoot("ShoulderPivot", Meters.of(1.15), Meters.of(0.55));
    targetShoulderLigament =
        shoulderRoot.append(
            new LoggedMechanismLigament2d(
                "TargetShoulder",
                SHOULDER_LENGTH,
                Goal.STOW.joints.shoulder(),
                3.0,
                new Color8Bit(Color.DARK_GRAY)));
    targetElbowLigament =
        targetShoulderLigament.append(
            new LoggedMechanismLigament2d(
                "TargetElbow",
                ELBOW_LENGTH,
                Goal.STOW.joints.elbow(),
                3.0,
                new Color8Bit(Color.DARK_GRAY)));
    measuredShoulderLigament =
        shoulderRoot.append(
            new LoggedMechanismLigament2d(
                "MeasuredShoulder",
                SHOULDER_LENGTH,
                SIM_STARTING_SHOULDER,
                7.0,
                new Color8Bit(Color.FIRST_BLUE)));
    measuredElbowLigament =
        measuredShoulderLigament.append(
            new LoggedMechanismLigament2d(
                "MeasuredElbow", ELBOW_LENGTH, SIM_STARTING_ELBOW, 5.0, new Color8Bit(Color.CYAN)));
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  // ---------------------------------------------------------------- public API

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

  /** End-effector point followed while the goal is {@link Goal#TRACKING}. */
  public void setTrackingSupplier(Supplier<Translation2d> supplier) {
    trackingSupplier = supplier;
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

  public JointAngles getAngles() {
    return new JointAngles(inputs.shoulderPosition, inputs.elbowPosition);
  }

  public Translation2d getEndEffector() {
    return kinematics.forward(getAngles());
  }

  public SysIdRoutine getShoulderSysIdRoutine() {
    return shoulderSysId;
  }

  public SysIdRoutine getElbowSysIdRoutine() {
    return elbowSysId;
  }

  // ---------------------------------------------------------------- commands

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(() -> atGoal() || state == State.JAMMED || state == State.FAULT);
        })
        .named("DoubleArm GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("DoubleArm Hold " + target);
  }

  /** Full SysId for the shoulder, then the elbow. */
  public Command sysIdAll() {
    return Command.sequence(shoulderSysId.all(), elbowSysId.all()).named("DoubleArm SysId All");
  }

  // ---------------------------------------------------------------- state machine

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("DoubleArm", inputs);

    JointAngles target = target();
    updateDetectors();
    State next = nextState(target);
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput(target);

    targetShoulderLigament.setAngle(target.shoulder());
    targetElbowLigament.setAngle(target.elbow());
    measuredShoulderLigament.setAngle(inputs.shoulderPosition);
    measuredElbowLigament.setAngle(inputs.elbowPosition);

    disconnectedAlert.set(state == State.FAULT);
    jammedAlert.set(state == State.JAMMED);
    unreachableAlert.set(unreachable);
    Mechanism2dCompat.recordOutput("DoubleArm/Mechanism2d", mechanism);
    Logger.recordOutput("DoubleArm/State", state);
    Logger.recordOutput("DoubleArm/Goal", goal);
    Logger.recordOutputMeasure("DoubleArm/TargetShoulder", target.shoulder());
    Logger.recordOutputMeasure("DoubleArm/TargetElbow", target.elbow());
    Logger.recordOutput("DoubleArm/EndEffector", getEndEffector());
    Logger.recordOutput("DoubleArm/AtGoal", atGoal);
    Logger.recordOutput("DoubleArm/Unreachable", unreachable);
  }

  private void updateDetectors() {
    if (state == State.MOVING) {
      boolean shoulderStalled =
          shoulderJamDetector.update(
              inputs.shoulderStatorCurrent,
              inputs.shoulderVelocity.abs(RadiansPerSecond) < STALL_VELOCITY.in(RadiansPerSecond));
      boolean elbowStalled =
          elbowJamDetector.update(
              inputs.elbowStatorCurrent,
              inputs.elbowVelocity.abs(RadiansPerSecond) < STALL_VELOCITY.in(RadiansPerSecond));
      boolean timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
      if (shoulderStalled || elbowStalled || timedOut) {
        jammed = true;
      }
    } else {
      shoulderJamDetector.reset();
      elbowJamDetector.reset();
    }
  }

  private State nextState(JointAngles target) {
    if (!inputs.shoulderConnected
        || !inputs.shoulderEncoderConnected
        || !inputs.elbowConnected
        || !inputs.elbowEncoderConnected) {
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
    boolean inTolerance =
        inputs.shoulderPosition.isNear(target.shoulder(), TOLERANCE)
            && inputs.elbowPosition.isNear(target.elbow(), TOLERANCE);
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
  }

  private void applyOutput(JointAngles target) {
    switch (state) {
      case DISABLED, FAULT, JAMMED -> io.stop();
      case MOVING, AT_GOAL -> {
        JointVoltages ff = gravityFeedforward();
        io.setShoulderPosition(target.shoulder(), ff.shoulder());
        io.setElbowPosition(target.elbow(), ff.elbow());
      }
      case SYSID -> {
        // The SysId command drives the joint under test; hold the other one.
        JointVoltages ff = gravityFeedforward();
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

  /**
   * Resolves the goal to clamped joint angles, keeping the last target if a point is unreachable.
   */
  private JointAngles target() {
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
    return Radians.of(Math.clamp(angle.in(Radians), min.in(Radians), max.in(Radians)));
  }

  // ---------------------------------------------------------------- SysId hooks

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
    if (state == State.FAULT || RobotState.isDisabled()) {
      return true;
    }
    Angle position = joint == Joint.SHOULDER ? inputs.shoulderPosition : inputs.elbowPosition;
    Angle min = joint == Joint.SHOULDER ? SHOULDER_MIN : ELBOW_MIN;
    Angle max = joint == Joint.SHOULDER ? SHOULDER_MAX : ELBOW_MAX;
    double radians = position.in(Radians);
    double margin = SYSID_LIMIT_MARGIN.in(Radians);
    return direction == Direction.FORWARD
        ? radians >= max.in(Radians) - margin
        : radians <= min.in(Radians) + margin;
  }
}
