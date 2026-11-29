package frc.robot.subsystems.rotatingintake;

import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.PIVOT_TYPE;
import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.Pivot.*;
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
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * 2024 Crescendo-style intake pivot (slapdown or four-bar, see {@code PIVOT_TYPE}) driven by its
 * own state machine. States match {@code Arm}: DISABLED, FAULT, MOVING, AT_GOAL, JAMMED, SYSID.
 */
public class IntakePivot implements Mechanism {
  /** Named angles from horizontal. */
  public enum Goal {
    STOW(Degrees.of(105.0)),
    DEPLOYED(Degrees.of(-5.0)),
    HANDOFF(Degrees.of(80.0));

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

  private final IntakePivotIO io;
  private final IntakePivotIOInputsAutoLogged inputs = new IntakePivotIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert(
          "intakepivot-disconnected",
          "Intake pivot motor or CANcoder disconnected.",
          Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert(
          "intakepivot-jammed", "Intake pivot jammed. Set a new goal to retry.", Alert.Level.HIGH);

  private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Meters.of(1.5), Meters.of(1.0));
  private final LoggedMechanismLigament2d targetLigament;
  private final LoggedMechanismLigament2d measuredLigament;

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Angle heldAngle = null;
  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;

  public IntakePivot(IntakePivotIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "IntakePivot",
            this,
            this::runSysIdVoltage,
            this::endSysId,
            this::atSysIdLimit,
            SYSID_CONFIG);
    LoggedMechanismRoot2d pivot =
        mechanism.getRoot("IntakePivot", Meters.of(1.07), Meters.of(0.20));
    targetLigament =
        pivot.append(
            new LoggedMechanismLigament2d(
                "Target",
                PIVOT_TYPE.simLength,
                Goal.STOW.angle,
                3.0,
                new Color8Bit(Color.DARK_GRAY)));
    measuredLigament =
        pivot.append(
            new LoggedMechanismLigament2d(
                "Measured",
                PIVOT_TYPE.simLength,
                SIM_STARTING_ANGLE,
                6.0,
                new Color8Bit(Color.DARK_ORANGE)));
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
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

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(() -> atGoal() || state == State.JAMMED || state == State.FAULT);
        })
        .named("IntakePivot GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("IntakePivot Hold " + target);
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("IntakePivot", inputs);

    updateDetectors();
    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput();

    Angle target = targetAngle();
    measuredLigament.setAngle(inputs.position);
    targetLigament.setAngle(target);

    disconnectedAlert.set(state == State.FAULT);
    jammedAlert.set(state == State.JAMMED);
    Mechanism2dCompat.recordOutput("IntakePivot/Mechanism2d", mechanism);
    Logger.recordOutput("IntakePivot/State", state);
    Logger.recordOutput("IntakePivot/Goal", goal);
    Logger.recordOutputMeasure("IntakePivot/TargetAngle", target);
    Logger.recordOutput("IntakePivot/AtGoal", atGoal);
  }

  private void updateDetectors() {
    if (state == State.MOVING) {
      boolean barelyMoving =
          inputs.velocity.abs(RadiansPerSecond) < STALL_VELOCITY.in(RadiansPerSecond);
      if (jamDetector.update(inputs.statorCurrent, barelyMoving)
          || stateTimer.hasElapsed(MOVE_TIMEOUT)) {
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
    Angle target = heldAngle != null ? heldAngle : goal.angle;
    return Radians.of(Math.clamp(target.in(Radians), MIN_ANGLE.in(Radians), MAX_ANGLE.in(Radians)));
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
    if (state == State.FAULT || RobotState.isDisabled()) {
      return true;
    }
    double radians = inputs.position.in(Radians);
    double margin = SYSID_LIMIT_MARGIN.in(Radians);
    return direction == Direction.FORWARD
        ? radians >= MAX_ANGLE.in(Radians) - margin
        : radians <= MIN_ANGLE.in(Radians) + margin;
  }
}
