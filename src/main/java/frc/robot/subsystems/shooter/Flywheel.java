package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.FlywheelConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * 2026 REBUILT-style flywheel driven by its own state machine.
 *
 * <ul>
 *   <li>{@code IDLE}: one neutral request; the flywheel coasts.
 *   <li>{@code SPINUP}: tracking target, not yet in tolerance.
 *   <li>{@code AT_SPEED}: in tolerance for the debounce time.
 *   <li>{@code RECOVERING}: was at speed, dropped out of tolerance (a shot, or a target change).
 *   <li>{@code FAULT} / {@code DISABLED} / {@code SYSID}: as for the other mechanisms.
 * </ul>
 */
public class Flywheel implements Mechanism {
  public enum Goal {
    IDLE,
    /** Follow the speed from {@link #setTrackingSupplier} (normally the shot map). */
    TRACKING
  }

  public enum State {
    DISABLED,
    FAULT,
    IDLE,
    SPINUP,
    AT_SPEED,
    RECOVERING,
    SYSID
  }

  private final FlywheelIO io;
  private final FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;
  private final Debouncer atSpeedDebouncer = new Debouncer(AT_SPEED_DEBOUNCE.in(Seconds));
  private final Alert disconnectedAlert =
      new Alert("flywheel-disconnected", "Flywheel motor disconnected.", Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.IDLE;
  private Supplier<AngularVelocity> trackingSupplier = () -> RPM.zero();
  private boolean sysIdActive = false;
  private double atSpeedTargetRpm = 0.0;
  private int shotCount = 0;

  public Flywheel(FlywheelIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "Flywheel",
            this,
            this::runSysIdVoltage,
            this::endSysId,
            this::atSysIdLimit,
            SYSID_CONFIG);
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setGoal(Goal newGoal) {
    goal = newGoal;
  }

  /** Speed followed while the goal is {@link Goal#TRACKING}. */
  public void setTrackingSupplier(Supplier<AngularVelocity> supplier) {
    trackingSupplier = supplier;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean atSpeed() {
    return state == State.AT_SPEED;
  }

  public AngularVelocity getVelocity() {
    return inputs.velocity;
  }

  /** Shots detected since boot (speed dips while the target was steady). */
  public int getShotCount() {
    return shotCount;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  /** Starts tracking and finishes once at speed. The flywheel keeps tracking afterwards. */
  public Command spinUp() {
    return run(coroutine -> {
          setGoal(Goal.TRACKING);
          coroutine.waitUntil(this::atSpeed);
        })
        .named("Flywheel Spin Up");
  }

  /** Holds a goal while the command runs, then idles. */
  public Command hold(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(Goal.IDLE))
        .named("Flywheel Hold " + target);
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Flywheel", inputs);

    AngularVelocity target = targetVelocity();
    State next = nextState(target);
    boolean shotDetected = false;
    if (next != state) {
      if (next == State.AT_SPEED) {
        atSpeedTargetRpm = target.in(RPM);
      }
      if (state == State.AT_SPEED && next == State.RECOVERING) {
        boolean dipped = inputs.velocity.in(RPM) < target.in(RPM) - TOLERANCE.in(RPM);
        boolean targetSteady = Math.abs(target.in(RPM) - atSpeedTargetRpm) < TOLERANCE.in(RPM);
        if (dipped && targetSteady) {
          shotCount++;
          shotDetected = true;
        }
      }
      state = next;
    }
    applyOutput(target);

    disconnectedAlert.set(state == State.FAULT);
    Logger.recordOutput("Flywheel/State", state);
    Logger.recordOutput("Flywheel/Goal", goal);
    Logger.recordOutputMeasure("Flywheel/TargetVelocity", target);
    Logger.recordOutput("Flywheel/AtSpeed", atSpeed());
    Logger.recordOutput("Flywheel/ShotDetected", shotDetected);
    Logger.recordOutput("Flywheel/ShotCount", shotCount);
    Logger.recordOutput("Flywheel/ControlSends", io.getControlSends());
  }

  private State nextState(AngularVelocity target) {
    if (!inputs.leaderConnected || !inputs.followerConnected) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdActive) {
      return State.SYSID;
    }
    if (goal == Goal.IDLE) {
      atSpeedDebouncer.calculate(false);
      return State.IDLE;
    }
    boolean inTolerance = inputs.velocity.isNear(target, TOLERANCE);
    if (atSpeedDebouncer.calculate(inTolerance)) {
      return State.AT_SPEED;
    }
    return state == State.AT_SPEED || state == State.RECOVERING ? State.RECOVERING : State.SPINUP;
  }

  private void applyOutput(AngularVelocity target) {
    switch (state) {
      case DISABLED, FAULT, IDLE -> io.stop();
      case SPINUP, AT_SPEED, RECOVERING -> io.setVelocity(target);
      case SYSID -> {
        // The SysId command drives the motors.
      }
    }
  }

  private AngularVelocity targetVelocity() {
    if (goal == Goal.IDLE) {
      return RPM.zero();
    }
    return RPM.of(Math.clamp(trackingSupplier.get().in(RPM), 0.0, MAX_VELOCITY.in(RPM)));
  }

  private void runSysIdVoltage(Voltage voltage) {
    sysIdActive = true;
    io.setVoltage(voltage);
  }

  private void endSysId() {
    sysIdActive = false;
    goal = Goal.IDLE;
  }

  private boolean atSysIdLimit(Direction direction) {
    return inputs.velocity.abs(RPM) >= SYSID_MAX_VELOCITY.in(RPM);
  }
}
