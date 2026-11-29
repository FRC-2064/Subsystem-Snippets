package frc.robot.subsystems.extensionintake;

import static frc.robot.subsystems.extensionintake.ExtensionIntakeConstants.Extension.*;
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
 * 2026 REBUILT-style intake slide driven by its own state machine. Same states as the elevator:
 * DISABLED, FAULT, HOMING (retract into the hardstop until it stalls, then zero), MOVING, AT_GOAL,
 * JAMMED, SYSID. Homing replaces the 2026 code's assumption that the slide is retracted at boot.
 */
public class IntakeExtension implements Mechanism {
  public enum Goal {
    STOW(Inches.of(0.0)),
    INTAKE(Inches.of(4.1)),
    /** Half extension; shuffle game pieces toward the indexer. */
    AGITATE(Inches.of(2.05));

    private final Distance extension;

    Goal(Distance extension) {
      this.extension = extension;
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

  private final IntakeExtensionIO io;
  private final IntakeExtensionIOInputsAutoLogged inputs = new IntakeExtensionIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector homingDetector = new StallDetector(HOMING_CURRENT, HOMING_DEBOUNCE);
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert(
          "intakeextension-disconnected", "Intake extension motor disconnected.", Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert(
          "intakeextension-jammed",
          "Intake extension jammed or failed to home. Set a new goal or rehome.",
          Alert.Level.HIGH);

  private static final Distance VISUAL_BASE_LENGTH = Inches.of(4.0);
  private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Meters.of(1.2), Meters.of(0.8));
  private final LoggedMechanismLigament2d targetLigament;
  private final LoggedMechanismLigament2d measuredLigament;

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Distance heldExtension = null;
  private boolean homed = false;
  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;

  public IntakeExtension(IntakeExtensionIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "IntakeExtension",
            this,
            this::runSysIdVoltage,
            this::endSysId,
            this::atSysIdLimit,
            SYSID_CONFIG);
    LoggedMechanismRoot2d rail = mechanism.getRoot("SlideRail", Meters.of(0.92), Meters.of(0.22));
    measuredLigament =
        rail.append(
            new LoggedMechanismLigament2d(
                "Measured",
                VISUAL_BASE_LENGTH,
                Degrees.zero(),
                6.0,
                new Color8Bit(Color.DARK_ORANGE)));
    measuredLigament.append(
        new LoggedMechanismLigament2d(
            "IntakeHead",
            Inches.of(4.0),
            Degrees.of(-90.0),
            6.0,
            new Color8Bit(Color.DARK_ORANGE)));
    LoggedMechanismRoot2d targetRoot =
        mechanism.getRoot("SlideTarget", Meters.of(0.92), Meters.of(0.26));
    targetLigament =
        targetRoot.append(
            new LoggedMechanismLigament2d(
                "Target", VISUAL_BASE_LENGTH, Degrees.zero(), 3.0, new Color8Bit(Color.DARK_GRAY)));
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setGoal(Goal newGoal) {
    if (newGoal != goal || heldExtension != null) {
      goal = newGoal;
      heldExtension = null;
      atGoal = false;
      atGoalDebouncer.calculate(false);
      stateTimer.restart();
    }
    jammed = false;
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

  public Distance getExtension() {
    return inputs.position;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(() -> atGoal() || state == State.JAMMED || state == State.FAULT);
        })
        .named("IntakeExtension GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("IntakeExtension Hold " + target);
  }

  public Command rehome() {
    return run(coroutine -> {
          homed = false;
          jammed = false;
          coroutine.waitUntil(() -> homed || state == State.JAMMED || state == State.FAULT);
        })
        .named("IntakeExtension Rehome");
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("IntakeExtension", inputs);

    updateDetectors();
    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput();

    Distance target = targetExtension();
    measuredLigament.setLength(VISUAL_BASE_LENGTH.plus(inputs.position));
    targetLigament.setLength(VISUAL_BASE_LENGTH.plus(target));

    disconnectedAlert.set(state == State.FAULT);
    jammedAlert.set(state == State.JAMMED);
    Mechanism2dCompat.recordOutput("IntakeExtension/Mechanism2d", mechanism);
    Logger.recordOutput("IntakeExtension/State", state);
    Logger.recordOutput("IntakeExtension/Goal", goal);
    Logger.recordOutputMeasure("IntakeExtension/TargetExtension", target);
    Logger.recordOutput("IntakeExtension/AtGoal", atGoal);
    Logger.recordOutput("IntakeExtension/Homed", homed);
  }

  private void updateDetectors() {
    if (inputs.motorReset) {
      homed = false;
    }
    boolean barelyMoving =
        inputs.velocity.abs(MetersPerSecond) < STALL_VELOCITY.in(MetersPerSecond);

    if (state == State.HOMING) {
      if (homingDetector.update(inputs.statorCurrent, barelyMoving)) {
        if (io.resetPosition(MIN_EXTENSION)) {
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
      if (jamDetector.update(inputs.statorCurrent, barelyMoving)
          || stateTimer.hasElapsed(MOVE_TIMEOUT)) {
        jammed = true;
      }
    } else {
      jamDetector.reset();
    }
  }

  private State nextState() {
    if (!inputs.connected) {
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
    boolean inTolerance = inputs.position.isNear(targetExtension(), TOLERANCE);
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
  }

  private void applyOutput() {
    switch (state) {
      case DISABLED, FAULT, JAMMED -> io.stop();
      case HOMING -> io.setVoltage(HOMING_VOLTAGE, true);
      case MOVING, AT_GOAL -> io.setPosition(targetExtension());
      case SYSID -> {
        // The SysId command drives the motor.
      }
    }
  }

  private Distance targetExtension() {
    Distance target = heldExtension != null ? heldExtension : goal.extension;
    return Meters.of(
        Math.clamp(target.in(Meters), MIN_EXTENSION.in(Meters), MAX_EXTENSION.in(Meters)));
  }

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
      heldExtension = inputs.position;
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
        ? meters >= MAX_EXTENSION.in(Meters) - margin
        : meters <= MIN_EXTENSION.in(Meters) + margin;
  }
}
