package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.FlywheelConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.Mechanism2dCompat;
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
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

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

  private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Meters.of(0.8), Meters.of(0.8));
  private final LoggedMechanismLigament2d[] spokes = new LoggedMechanismLigament2d[4];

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
    LoggedMechanismRoot2d base =
        mechanism.getRoot("FlywheelBase", Meters.of(0.35), Meters.of(0.15));
    base.append(
        new LoggedMechanismLigament2d(
            "Mount", Meters.of(0.30), Degrees.of(90.0), 5.0, new Color8Bit(Color.DARK_GRAY)));
    LoggedMechanismRoot2d hub = mechanism.getRoot("FlywheelHub", Meters.of(0.35), Meters.of(0.45));
    for (int i = 0; i < 4; i++) {
      spokes[i] =
          hub.append(
              new LoggedMechanismLigament2d(
                  "Spoke" + i,
                  Inches.of(3.0),
                  Degrees.of(90.0 * i),
                  5.0,
                  new Color8Bit(Color.DARK_GRAY)));
    }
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

  /** Starts tracking and finishes once at speed (or on fault). Keeps tracking afterwards. */
  public Command spinUp() {
    return run(coroutine -> {
          setGoal(Goal.TRACKING);
          coroutine.waitUntil(() -> atSpeed() || state == State.FAULT);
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
    if (next == State.AT_SPEED) {
      // Refresh every loop while AT_SPEED so shot detection still works during shoot-on-the-move.
      atSpeedTargetRpm = target.in(RPM);
    }
    if (next != state) {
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

    Color8Bit color =
        switch (state) {
          case AT_SPEED -> new Color8Bit(Color.CHARTREUSE);
          case SPINUP -> new Color8Bit(Color.DARK_ORANGE);
          case RECOVERING -> new Color8Bit(Color.CORAL);
          case FAULT -> new Color8Bit(Color.CRIMSON);
          default -> new Color8Bit(Color.DARK_GRAY);
        };
    double deg = inputs.position.in(Degrees);
    for (int i = 0; i < 4; i++) {
      spokes[i].setAngle(deg + 90.0 * i);
      spokes[i].setColor(color);
    }
    disconnectedAlert.set(state == State.FAULT);
    Mechanism2dCompat.recordOutput("Flywheel/Mechanism2d", mechanism);
    Logger.recordOutput("Flywheel/State", state);
    Logger.recordOutput("Flywheel/Goal", goal);
    Logger.recordOutputMeasure("Flywheel/TargetVelocity", target);
    Logger.recordOutput("Flywheel/AtSpeed", atSpeed());
    Logger.recordOutput("Flywheel/ShotDetected", shotDetected);
    Logger.recordOutput("Flywheel/ShotCount", shotCount);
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
    // Only treat a steady-target dip as RECOVERING; a large setpoint jump returns to SPINUP so
    // the coordinator does not keep feeding at the wrong RPM.
    boolean targetSteady = Math.abs(target.in(RPM) - atSpeedTargetRpm) < TOLERANCE.in(RPM);
    return (state == State.AT_SPEED || state == State.RECOVERING) && targetSteady
        ? State.RECOVERING
        : State.SPINUP;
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
      goal = Goal.IDLE;
    }
    io.stop();
  }

  private boolean atSysIdLimit(Direction direction) {
    if (state == State.FAULT || RobotState.isDisabled()) {
      return true;
    }
    double rpm = inputs.velocity.in(RPM);
    double maxRpm = SYSID_MAX_VELOCITY.in(RPM);
    return direction == Direction.FORWARD ? rpm >= maxRpm : rpm <= -maxRpm;
  }
}
