package frc.robot.subsystems.climber;

import static frc.robot.subsystems.climber.ClimberConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.Mechanism2dCompat;
import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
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
 * Telescoping/winch climber driven by an explicit state machine with mechanical ratchet sequencing.
 *
 * <ul>
 *   <li>{@code DISABLED}: motors neutral, ratchet engaged so a climbed robot stays hung.
 *   <li>{@code FAULT}: a motor disconnected; motors neutral until reconnected.
 *   <li>{@code HOMING}: disengages ratchet, drives down until hardstop stall, zeroes position.
 *   <li>{@code RELEASING_RATCHET}: waits {@code RATCHET_RELEASE_TIME} after commanding the ratchet
 *       open before extending upward so the pawl never binds under motor torque.
 *   <li>{@code DEPLOYING}: extends unloaded (Slot 0) toward {@code DEPLOY} or {@code STOW}.
 *   <li>{@code CLIMBING}: retracts under load (Slot 1) with ratchet engaged toward {@code CLIMB}.
 *   <li>{@code CLIMBED}: reached climb height; ratchet locked and motors neutral/braked.
 *   <li>{@code AT_GOAL}: settled at {@code STOW} or {@code DEPLOY}.
 *   <li>{@code JAMMED}: stalled or timed out; clears on new goal or {@link #rehome()}.
 *   <li>{@code SYSID}: SysId test active (ratchet disengaged for free travel).
 * </ul>
 */
public class Climber implements Mechanism {
  public enum Goal {
    STOW(MIN_EXTENSION),
    DEPLOY(DEPLOY_EXTENSION),
    CLIMB(CLIMB_EXTENSION);

    private final Distance extension;

    Goal(Distance extension) {
      this.extension = extension;
    }
  }

  public enum State {
    DISABLED,
    FAULT,
    HOMING,
    RELEASING_RATCHET,
    DEPLOYING,
    CLIMBING,
    CLIMBED,
    AT_GOAL,
    JAMMED,
    SYSID
  }

  private final ClimberIO io;
  private final ClimberIOInputsAutoLogged inputs = new ClimberIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector homingDetector = new StallDetector(HOMING_CURRENT, HOMING_DEBOUNCE);
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert("climber-disconnected", "Climber motor disconnected.", Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert(
          "climber-jammed",
          "Climber jammed or failed to home. Set a new goal or rehome.",
          Alert.Level.HIGH);

  private static final Distance VISUAL_BASE_HEIGHT = Meters.of(0.25);
  private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Meters.of(0.8), Meters.of(1.2));
  private final LoggedMechanismLigament2d targetLigament;
  private final LoggedMechanismLigament2d measuredLigament;

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private boolean homed = false;
  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;

  public Climber(ClimberIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "Climber",
            this,
            this::runSysIdVoltage,
            this::endSysId,
            this::atSysIdLimit,
            SYSID_CONFIG);

    LoggedMechanismRoot2d root = mechanism.getRoot("Climber", Meters.of(0.4), Meters.of(0.1));
    root.append(
        new LoggedMechanismLigament2d(
            "Frame",
            VISUAL_BASE_HEIGHT.plus(MAX_EXTENSION),
            Degrees.of(90.0),
            6.0,
            new Color8Bit(Color.DARK_GRAY)));
    targetLigament =
        root.append(
            new LoggedMechanismLigament2d(
                "Target", VISUAL_BASE_HEIGHT, Degrees.of(90.0), 10.0, new Color8Bit(Color.GOLD)));
    measuredLigament =
        root.append(
            new LoggedMechanismLigament2d(
                "Measured", VISUAL_BASE_HEIGHT, Degrees.of(90.0), 6.0, new Color8Bit(Color.GREEN)));

    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setGoal(Goal newGoal) {
    if (newGoal != goal) {
      jammed = false;
      atGoal = false;
      atGoalDebouncer.calculate(false);
    }
    goal = newGoal;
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

  public boolean isClimbed() {
    return state == State.CLIMBED;
  }

  public Distance getExtension() {
    return inputs.position;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(this::atGoal);
        })
        .named("Climber GoTo " + target);
  }

  public Command rehome() {
    return run(coroutine -> {
          homed = false;
          jammed = false;
          coroutine.waitUntil(() -> homed || jammed);
        })
        .named("Climber Rehome");
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Climber", inputs);

    boolean connected = inputs.leaderConnected && inputs.followerConnected;
    disconnectedAlert.set(!connected);
    if (inputs.leaderReset) {
      homed = false;
    }

    State next = nextState(connected);
    if (next != state) {
      state = next;
      stateTimer.restart();
      homingDetector.reset();
      jamDetector.reset();
      atGoalDebouncer.calculate(false);
    }

    jammedAlert.set(state == State.JAMMED);
    applyState();

    Distance setpoint = goal.extension;
    targetLigament.setLength(VISUAL_BASE_HEIGHT.plus(setpoint));
    measuredLigament.setLength(VISUAL_BASE_HEIGHT.plus(inputs.position));
    Mechanism2dCompat.recordOutput("Climber/Mechanism2d", mechanism);

    Logger.recordOutput("Climber/State", state);
    Logger.recordOutput("Climber/Goal", goal);
    Logger.recordOutputMeasure("Climber/Setpoint", setpoint);
    Logger.recordOutput("Climber/AtGoal", atGoal);
    Logger.recordOutput("Climber/Homed", homed);
  }

  private State nextState(boolean connected) {
    if (RobotState.isDisabled()) {
      atGoal = false;
      return State.DISABLED;
    }
    if (!connected) {
      atGoal = false;
      return State.FAULT;
    }
    if (sysIdActive) {
      atGoal = false;
      return State.SYSID;
    }
    if (jammed) {
      atGoal = false;
      return State.JAMMED;
    }
    boolean barelyMoving = inputs.velocity.abs(MetersPerSecond) < STALL_SPEED.in(MetersPerSecond);

    if (!homed) {
      atGoal = false;
      if (state == State.HOMING && homingDetector.update(inputs.statorCurrent, barelyMoving)) {
        if (io.resetPosition(MIN_EXTENSION)) {
          homed = true;
        }
      } else if (state == State.HOMING && stateTimer.hasElapsed(HOMING_TIMEOUT)) {
        jammed = true;
        return State.JAMMED;
      } else {
        return State.HOMING;
      }
    }

    double errorMeters = Math.abs(goal.extension.in(Meters) - inputs.position.in(Meters));
    boolean inTolerance = errorMeters <= POSITION_TOLERANCE.in(Meters);
    boolean settled = atGoalDebouncer.calculate(inTolerance);

    if (goal == Goal.CLIMB) {
      if (settled || state == State.CLIMBED) {
        atGoal = true;
        return State.CLIMBED;
      }
      if (state == State.CLIMBING
          && (jamDetector.update(inputs.statorCurrent, barelyMoving)
              || stateTimer.hasElapsed(MOVE_TIMEOUT))) {
        jammed = true;
        atGoal = false;
        return State.JAMMED;
      }
      atGoal = false;
      return State.CLIMBING;
    }

    if (settled) {
      atGoal = true;
      return State.AT_GOAL;
    }

    // Extending upward requires releasing the ratchet pawl before applying upward motor torque.
    boolean movingUp = goal.extension.in(Meters) > inputs.position.in(Meters);
    if (HAS_RATCHET_SERVO && movingUp) {
      if (inputs.ratchetEngaged
          || (state == State.RELEASING_RATCHET && !stateTimer.hasElapsed(RATCHET_RELEASE_TIME))) {
        atGoal = false;
        return State.RELEASING_RATCHET;
      }
    }

    if (state == State.DEPLOYING
        && (jamDetector.update(inputs.statorCurrent, barelyMoving)
            || stateTimer.hasElapsed(MOVE_TIMEOUT))) {
      jammed = true;
      atGoal = false;
      return State.JAMMED;
    }

    atGoal = false;
    return State.DEPLOYING;
  }

  private void applyState() {
    switch (state) {
      case DISABLED, FAULT, JAMMED -> {
        io.setRatchetEngaged(true);
        io.stop();
      }
      case HOMING -> {
        io.setRatchetEngaged(false);
        io.setVoltage(HOMING_VOLTAGE, true);
      }
      case RELEASING_RATCHET -> {
        io.setRatchetEngaged(false);
        io.stop();
      }
      case DEPLOYING -> {
        io.setRatchetEngaged(false);
        io.setPosition(goal.extension, 0);
      }
      case CLIMBING -> {
        io.setRatchetEngaged(true);
        io.setPosition(goal.extension, 1);
      }
      case CLIMBED -> {
        // Ratchet + brake mode hold the robot safely with zero motor heat.
        io.setRatchetEngaged(true);
        io.stop();
      }
      case AT_GOAL -> {
        io.setRatchetEngaged(goal == Goal.STOW);
        io.setPosition(goal.extension, 0);
      }
      case SYSID -> io.setRatchetEngaged(false);
    }
  }

  private void runSysIdVoltage(Voltage volts) {
    sysIdActive = true;
    io.setRatchetEngaged(false);
    io.setVoltage(volts, false);
  }

  private void endSysId() {
    sysIdActive = false;
    io.stop();
  }

  private boolean atSysIdLimit(Direction direction) {
    double margin = SYSID_LIMIT_MARGIN.in(Meters);
    return direction == Direction.FORWARD
        ? inputs.position.in(Meters) >= MAX_EXTENSION.in(Meters) - margin
        : inputs.position.in(Meters) <= MIN_EXTENSION.in(Meters) + margin;
  }
}
