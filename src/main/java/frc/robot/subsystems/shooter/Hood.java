package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.HoodConstants.*;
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
 * 2026 REBUILT-style shooter hood driven by its own state machine. States match {@code Arm}:
 * DISABLED, FAULT, MOVING, AT_GOAL, JAMMED, SYSID.
 */
public class Hood implements Mechanism {
  public enum Goal {
    STOW(Degrees.of(0.0)),
    /** Follow the angle from {@link #setTrackingSupplier} (normally the shot map). */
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

  private final HoodIO io;
  private final HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert("hood-disconnected", "Hood motor or CANcoder disconnected.", Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert("hood-jammed", "Hood jammed. Set a new goal to retry.", Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Supplier<Angle> trackingSupplier = () -> MIN_ANGLE;
  private Angle heldAngle = null;
  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;

  public Hood(HoodIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "Hood", this, this::runSysIdVoltage, this::endSysId, this::atSysIdLimit, SYSID_CONFIG);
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

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(this::atGoal);
        })
        .named("Hood GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("Hood Hold " + target);
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Hood", inputs);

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
    Logger.recordOutput("Hood/State", state);
    Logger.recordOutput("Hood/Goal", goal);
    Logger.recordOutputMeasure("Hood/TargetAngle", targetAngle());
    Logger.recordOutput("Hood/AtGoal", atGoal);
    Logger.recordOutput("Hood/ControlSends", io.getControlSends());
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
