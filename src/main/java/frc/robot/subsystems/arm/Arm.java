package frc.robot.subsystems.arm;

import static frc.robot.subsystems.arm.ArmConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * 2024 Crescendo-style single-jointed arm (shooter pivot / amp arm) driven by its own state
 * machine.
 *
 * <ul>
 *   <li>{@code DISABLED}: robot disabled; motor neutral.
 *   <li>{@code FAULT}: motor or CANcoder disconnected; motor neutral until both reconnect.
 *   <li>{@code MOVING} / {@code AT_GOAL}: Motion Magic to the goal angle.
 *   <li>{@code JAMMED}: stalled while moving or a move timed out; neutral until a new goal.
 *   <li>{@code SYSID}: a SysId test is driving the motor.
 * </ul>
 *
 * <p>No homing state: the fused CANcoder gives an absolute angle at boot.
 */
public class Arm implements Mechanism {
  /** Named angles from horizontal. {@code TRACKING} follows {@link #setTrackingSupplier}. */
  public enum Goal {
    STOW(Degrees.of(-10.0)),
    INTAKE(Degrees.of(-5.0)),
    SUBWOOFER(Degrees.of(55.0)),
    PODIUM(Degrees.of(32.0)),
    AMP(Degrees.of(100.0)),
    TRAP(Degrees.of(110.0)),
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

  private final ArmIO io;
  private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert("arm-disconnected", "Arm motor or CANcoder disconnected.", Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert("arm-jammed", "Arm jammed. Set a new goal to retry.", Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Supplier<Angle> trackingSupplier = () -> Goal.STOW.angle;
  private Angle heldAngle = null;

  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;

  public Arm(ArmIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "Arm", this, this::runSysIdVoltage, this::endSysId, this::atSysIdLimit, SYSID_CONFIG);
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  // ---------------------------------------------------------------- public API

  /** Requests a goal. Also clears a jam so the arm retries. */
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

  /** Angle followed while the goal is {@link Goal#TRACKING}. */
  public void setTrackingSupplier(Supplier<Angle> supplier) {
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

  public Angle getAngle() {
    return inputs.position;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  // ---------------------------------------------------------------- commands

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(this::atGoal);
        })
        .named("Arm GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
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

  // ---------------------------------------------------------------- state machine

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm", inputs);

    updateDetectors();
    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput();

    disconnectedAlert.set(state == State.FAULT);
    jammedAlert.set(state == State.JAMMED);
    Logger.recordOutput("Arm/State", state);
    Logger.recordOutput("Arm/Goal", goal);
    Logger.recordOutputMeasure("Arm/TargetAngle", targetAngle());
    Logger.recordOutput("Arm/AtGoal", atGoal);
    Logger.recordOutput("Arm/ControlSends", io.getControlSends());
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

  private State nextState() {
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
    boolean inTolerance = inputs.position.isNear(targetAngle(), TOLERANCE);
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
  }

  private void applyOutput() {
    switch (state) {
      case DISABLED, FAULT, JAMMED -> io.stop();
      case MOVING, AT_GOAL -> io.setPosition(targetAngle());
      case SYSID -> {
        // The SysId command drives the motor.
      }
    }
  }

  private Angle targetAngle() {
    Angle target;
    if (heldAngle != null) {
      target = heldAngle;
    } else if (goal == Goal.TRACKING) {
      target = trackingSupplier.get();
    } else {
      target = goal.angle;
    }
    return Radians.of(Math.clamp(target.in(Radians), MIN_ANGLE.in(Radians), MAX_ANGLE.in(Radians)));
  }

  // ---------------------------------------------------------------- SysId hooks

  private void runSysIdVoltage(Voltage voltage) {
    sysIdActive = true;
    io.setVoltage(voltage);
  }

  private void endSysId() {
    sysIdActive = false;
    heldAngle = inputs.position;
  }

  private boolean atSysIdLimit(Direction direction) {
    double radians = inputs.position.in(Radians);
    double margin = SYSID_LIMIT_MARGIN.in(Radians);
    return direction == Direction.FORWARD
        ? radians >= MAX_ANGLE.in(Radians) - margin
        : radians <= MIN_ANGLE.in(Radians) + margin;
  }
}
