package frc.robot.subsystems.turret;

import static frc.robot.subsystems.turret.TurretConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.Mechanism2dCompat;
import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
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
 * 2026 REBUILT-style turret driven by its own state machine.
 *
 * <p>While tracking, the robot-relative target is wrapped to the equivalent angle inside the travel
 * limits closest to the current position, and the target's angular velocity (relative to the robot)
 * is fed forward so the turret keeps up with a moving target.
 *
 * <ul>
 *   <li>{@code DISABLED}: robot disabled; motor neutral.
 *   <li>{@code FAULT}: a device is disconnected or the absolute angle is unresolved.
 *   <li>{@code MOVING} / {@code AT_GOAL}: Motion Magic to the wrapped target.
 *   <li>{@code JAMMED}: stalled while moving or a fixed move timed out.
 *   <li>{@code SYSID}: a SysId test is driving the motor.
 * </ul>
 */
public class Turret implements Mechanism {
  public enum Goal {
    CENTER(Degrees.of(0.0)),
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

  /** A wrapped turret target and whether the requested direction is inside the travel limits. */
  public record WrapResult(Angle angle, boolean reachable) {}

  private final TurretIO io;
  private final TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert("turret-disconnected", "Turret motor or CANcoder disconnected.", Alert.Level.HIGH);
  private final Alert unseededAlert =
      new Alert(
          "turret-unseeded",
          "Turret absolute angle unresolved: CRT encoders disagree. Check offsets, then reseed.",
          Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert("turret-jammed", "Turret jammed. Set a new goal to retry.", Alert.Level.HIGH);

  // Top-down 2D stick view (for AdvantageScope's Mechanism tab; 3D aim line is in TurretShooter).
  private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Meters.of(1.0), Meters.of(1.0));
  private final LoggedMechanismLigament2d targetLigament;
  private final LoggedMechanismLigament2d measuredLigament;

  private State state = State.DISABLED;
  private Goal goal = Goal.CENTER;
  private Supplier<Rotation2d> trackingTarget = () -> Rotation2d.ZERO;
  private Supplier<AngularVelocity> trackingVelocity = () -> RadiansPerSecond.zero();
  private Angle heldAngle = null;
  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;
  private boolean targetReachable = true;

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
    LoggedMechanismRoot2d center =
        mechanism.getRoot("TurretCenter", Meters.of(0.5), Meters.of(0.5));
    center.append(
        new LoggedMechanismLigament2d(
            "MinLimit", Meters.of(0.25), MIN_ANGLE, 2.0, new Color8Bit(Color.DARK_GRAY)));
    center.append(
        new LoggedMechanismLigament2d(
            "MaxLimit", Meters.of(0.25), MAX_ANGLE, 2.0, new Color8Bit(Color.DARK_GRAY)));
    targetLigament =
        center.append(
            new LoggedMechanismLigament2d(
                "Target", Meters.of(0.35), Degrees.zero(), 3.0, new Color8Bit(Color.YELLOW)));
    measuredLigament =
        center.append(
            new LoggedMechanismLigament2d(
                "Measured", Meters.of(0.40), Degrees.zero(), 6.0, new Color8Bit(Color.CYAN)));
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  /**
   * Of all angles equivalent to {@code target} (target + k turns), picks the one inside [min, max]
   * closest to {@code current}. If none is inside, returns the equivalent nearest the middle of the
   * range clamped to the limits, marked unreachable.
   */
  public static WrapResult wrap(Rotation2d target, Angle current, Angle min, Angle max) {
    double t = target.getRotations();
    double now = current.in(Rotations);
    double lo = min.in(Rotations);
    double hi = max.in(Rotations);

    double best = Double.NaN;
    for (int k = (int) Math.floor(lo - t) - 1; k <= (int) Math.ceil(hi - t) + 1; k++) {
      double candidate = t + k;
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
    double nearestMiddle = t + Math.round((lo + hi) / 2.0 - t);
    return new WrapResult(Rotations.of(Math.clamp(nearestMiddle, lo, hi)), false);
  }

  public void setGoal(Goal newGoal) {
    if (newGoal != goal || heldAngle != null) {
      goal = newGoal;
      heldAngle = null;
      atGoal = false;
      atGoalDebouncer.calculate(false);
      stateTimer.restart();
    }
    jammed = false;
  }

  /**
   * @param robotRelativeTarget direction to aim, relative to robot forward
   * @param targetVelocity how fast that robot-relative direction is changing (counter-clockwise
   *     positive): the target's bearing rate minus the robot's yaw rate. Fed forward while
   *     tracking.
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

  public boolean atGoal() {
    return atGoal;
  }

  public Angle getAngle() {
    return inputs.position;
  }

  /** Whether the last target was inside the travel limits. */
  public boolean isTargetReachable() {
    return targetReachable;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(() -> atGoal() || state == State.JAMMED || state == State.FAULT);
        })
        .named("Turret GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("Turret Hold " + target);
  }

  /** Re-solves the absolute angle (CRT mode) and finishes once seeded (or on fault). */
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

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Turret", inputs);

    WrapResult target = target();
    targetReachable = target.reachable();
    updateDetectors();
    State next = nextState(target);
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput(target);

    boolean connected =
        inputs.motorConnected && inputs.encoderAConnected && inputs.encoderBConnected;
    disconnectedAlert.set(!connected);
    unseededAlert.set(connected && !inputs.seeded);
    jammedAlert.set(state == State.JAMMED);
    measuredLigament.setAngle(inputs.position);
    targetLigament.setAngle(target.angle());
    Mechanism2dCompat.recordOutput("Turret/Mechanism2d", mechanism);
    Logger.recordOutput("Turret/State", state);
    Logger.recordOutput("Turret/Goal", goal);
    Logger.recordOutputMeasure("Turret/TargetAngle", target.angle());
    Logger.recordOutput("Turret/TargetUnreachable", !target.reachable());
    Logger.recordOutput("Turret/AtGoal", atGoal);
  }

  private void updateDetectors() {
    if (state == State.MOVING) {
      boolean barelyMoving =
          inputs.velocity.abs(RadiansPerSecond) < STALL_VELOCITY.in(RadiansPerSecond);
      boolean stalled = jamDetector.update(inputs.statorCurrent, barelyMoving);
      boolean timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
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
    boolean inTolerance = inputs.position.isNear(target.angle(), TOLERANCE);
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

  private WrapResult target() {
    if (heldAngle != null) {
      return new WrapResult(heldAngle, true);
    }
    if (goal == Goal.TRACKING) {
      return wrap(trackingTarget.get(), inputs.position, MIN_ANGLE, MAX_ANGLE);
    }
    double clamped =
        Math.clamp(goal.angle.in(Radians), MIN_ANGLE.in(Radians), MAX_ANGLE.in(Radians));
    return new WrapResult(Radians.of(clamped), true);
  }

  /**
   * Moves the turret at the tracked target's angular velocity while tracking a reachable target.
   */
  private Voltage feedforward() {
    if (goal != Goal.TRACKING || heldAngle != null || !targetReachable) {
      return Volts.zero();
    }
    return Volts.of(KV * trackingVelocity.get().in(RotationsPerSecond));
  }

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
    if (!inputs.seeded || state == State.FAULT || RobotState.isDisabled()) {
      return true;
    }
    double radians = inputs.position.in(Radians);
    double margin = SYSID_LIMIT_MARGIN.in(Radians);
    return direction == Direction.FORWARD
        ? radians >= MAX_ANGLE.in(Radians) - margin
        : radians <= MIN_ANGLE.in(Radians) + margin;
  }
}
