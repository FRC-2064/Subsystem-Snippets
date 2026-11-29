package frc.robot.subsystems.elevator;

import static frc.robot.subsystems.elevator.ElevatorConstants.*;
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
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * 2025 Reefscape-style elevator driven by its own state machine.
 *
 * <p>The elevator owns its goal. Commands and the superstructure only call {@link #setGoal}; the
 * periodic callback runs the state machine and commands the motor controller via Phoenix 6.
 *
 * <ul>
 *   <li>{@code DISABLED}: robot disabled; motors neutral.
 *   <li>{@code FAULT}: a motor is disconnected; motors neutral until it reconnects.
 *   <li>{@code HOMING}: drives down until it stalls on the hardstop, then zeroes. Runs on first
 *       enable, after a motor reboot, and on {@link #rehome()}.
 *   <li>{@code MOVING} / {@code AT_GOAL}: Motion Magic to the goal height.
 *   <li>{@code JAMMED}: stalled while moving, a move timed out, or homing timed out; motors neutral
 *       until a new goal is set or the elevator is rehomed.
 *   <li>{@code SYSID}: a SysId test is driving the motors.
 * </ul>
 */
public class Elevator implements Mechanism {
  /** Named heights. {@code TRACKING} follows the supplier from {@link #setTrackingSupplier}. */
  public enum Goal {
    STOW(Inches.of(0.0)),
    CORAL_STATION(Inches.of(3.0)),
    PROCESSOR(Inches.of(2.0)),
    L1(Inches.of(10.0)),
    L2(Inches.of(18.0)),
    L3(Inches.of(34.0)),
    L4(Inches.of(60.0)),
    LOWER_ALGAE(Inches.of(26.0)),
    UPPER_ALGAE(Inches.of(42.0)),
    BARGE(Inches.of(70.0)),
    TRACKING(null);

    private final Distance height;

    Goal(Distance height) {
      this.height = height;
    }
  }

  public enum State {
    DISABLED,
    FAULT,
    HOMING,
    MOVING,
    AT_GOAL,
    JAMMED,
    SYSID
  }

  private final ElevatorIO io;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector homingDetector = new StallDetector(HOMING_CURRENT, HOMING_DEBOUNCE);
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert("elevator-disconnected", "Elevator motor disconnected.", Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert(
          "elevator-jammed",
          "Elevator jammed or failed to home. Set a new goal or rehome.",
          Alert.Level.HIGH);

  private static final Distance VISUAL_BASE_HEIGHT = Meters.of(0.35);
  private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Meters.of(1.0), Meters.of(2.5));
  private final LoggedMechanismLigament2d targetLigament;
  private final LoggedMechanismLigament2d measuredLigament;

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Supplier<Distance> trackingSupplier = () -> MIN_HEIGHT;

  /** Where to hold after a SysId test; cleared by the next goal. */
  private Distance heldHeight = null;

  private boolean homed = false;
  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;

  public Elevator(ElevatorIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "Elevator",
            this,
            this::runSysIdVoltage,
            this::endSysId,
            this::atSysIdLimit,
            SYSID_CONFIG);
    LoggedMechanismRoot2d mastRoot = mechanism.getRoot("Mast", Meters.of(0.50), Meters.of(0.15));
    mastRoot.append(
        new LoggedMechanismLigament2d(
            "OuterStage", Meters.of(0.95), Degrees.of(90.0), 8.0, new Color8Bit(Color.DARK_GRAY)));
    measuredLigament =
        mastRoot.append(
            new LoggedMechanismLigament2d(
                "Carriage", VISUAL_BASE_HEIGHT, Degrees.of(90.0), 6.0, new Color8Bit(Color.CYAN)));
    LoggedMechanismRoot2d targetRoot =
        mechanism.getRoot("Target", Meters.of(0.54), Meters.of(0.15));
    targetLigament =
        targetRoot.append(
            new LoggedMechanismLigament2d(
                "TargetHeight",
                VISUAL_BASE_HEIGHT,
                Degrees.of(90.0),
                3.0,
                new Color8Bit(Color.DARK_GRAY)));
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  // ---------------------------------------------------------------- public API

  /** Requests a goal. Also clears a jam so the elevator retries. */
  public void setGoal(Goal newGoal) {
    if (newGoal != goal || heldHeight != null) {
      goal = newGoal;
      heldHeight = null;
      atGoal = false;
      atGoalDebouncer.calculate(false);
      stateTimer.restart();
    }
    jammed = false;
  }

  /** Height followed while the goal is {@link Goal#TRACKING}. */
  public void setTrackingSupplier(Supplier<Distance> supplier) {
    trackingSupplier = supplier;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  /** True once the elevator has settled at the current goal. */
  public boolean atGoal() {
    return atGoal;
  }

  public Distance getHeight() {
    return inputs.position;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  // ---------------------------------------------------------------- commands

  /** Sets the goal and finishes when the elevator reaches it (or jams/faults). */
  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(() -> atGoal() || state == State.JAMMED || state == State.FAULT);
        })
        .named("Elevator GoTo " + target);
  }

  /** Holds a goal while the command runs, then restores the previous goal. */
  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("Elevator Hold " + target);
  }

  /** Re-runs current-based homing and finishes when homed (or on jam/fault). */
  public Command rehome() {
    return run(coroutine -> {
          homed = false;
          jammed = false;
          coroutine.waitUntil(() -> homed || state == State.JAMMED || state == State.FAULT);
        })
        .named("Elevator Rehome");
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
    Logger.processInputs("Elevator", inputs);

    updateDetectors();
    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput();

    Distance target = targetHeight();
    measuredLigament.setLength(VISUAL_BASE_HEIGHT.plus(inputs.position));
    targetLigament.setLength(VISUAL_BASE_HEIGHT.plus(target));

    disconnectedAlert.set(state == State.FAULT);
    jammedAlert.set(state == State.JAMMED);
    Mechanism2dCompat.recordOutput("Elevator/Mechanism2d", mechanism);
    Logger.recordOutput("Elevator/State", state);
    Logger.recordOutput("Elevator/Goal", goal);
    Logger.recordOutputMeasure("Elevator/TargetHeight", target);
    Logger.recordOutput("Elevator/AtGoal", atGoal);
    Logger.recordOutput("Elevator/Homed", homed);
  }

  private void updateDetectors() {
    if (inputs.leaderReset) {
      homed = false;
    }
    boolean barelyMoving =
        inputs.velocity.abs(MetersPerSecond) < STALL_VELOCITY.in(MetersPerSecond);

    if (state == State.HOMING) {
      if (homingDetector.update(inputs.statorCurrent, barelyMoving)) {
        if (io.resetPosition(MIN_HEIGHT)) {
          homed = true;
          homingDetector.reset();
        }
      } else if (stateTimer.hasElapsed(HOMING_TIMEOUT)) {
        jammed = true;
      }
    } else {
      homingDetector.reset();
    }

    if (state == State.MOVING) {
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
    if (!inputs.leaderConnected || !inputs.followerConnected) {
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
    if (!homed) {
      return State.HOMING;
    }
    boolean inTolerance = inputs.position.isNear(targetHeight(), TOLERANCE);
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
  }

  private void applyOutput() {
    switch (state) {
      case DISABLED, FAULT, JAMMED -> io.stop();
      case HOMING -> io.setVoltage(HOMING_VOLTAGE, true);
      case MOVING, AT_GOAL -> io.setPosition(targetHeight());
      case SYSID -> {
        // The SysId command drives the motors.
      }
    }
  }

  private Distance targetHeight() {
    Distance target;
    if (heldHeight != null) {
      target = heldHeight;
    } else if (goal == Goal.TRACKING) {
      target = trackingSupplier.get();
    } else {
      target = goal.height;
    }
    return Meters.of(Math.clamp(target.in(Meters), MIN_HEIGHT.in(Meters), MAX_HEIGHT.in(Meters)));
  }

  // ---------------------------------------------------------------- SysId hooks

  private void runSysIdVoltage(Voltage voltage) {
    if (state == State.FAULT || RobotState.isDisabled()) {
      io.stop();
      return;
    }
    sysIdActive = true;
    io.setVoltage(voltage, false);
  }

  private void endSysId() {
    if (sysIdActive) {
      sysIdActive = false;
      heldHeight = inputs.position;
    }
    io.stop();
  }

  private boolean atSysIdLimit(Direction direction) {
    if (!homed || state == State.FAULT || RobotState.isDisabled()) {
      return true;
    }
    double meters = inputs.position.in(Meters);
    double margin = SYSID_LIMIT_MARGIN.in(Meters);
    return direction == Direction.FORWARD
        ? meters >= MAX_HEIGHT.in(Meters) - margin
        : meters <= MIN_HEIGHT.in(Meters) + margin;
  }
}
