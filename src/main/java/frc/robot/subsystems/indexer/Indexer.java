package frc.robot.subsystems.indexer;

import static frc.robot.subsystems.indexer.IndexerConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/**
 * 2026 REBUILT-style indexer (spindexer + kicker) driven by its own state machine.
 *
 * <ul>
 *   <li>{@code IDLE}: both neutral.
 *   <li>{@code FEEDING}: spindexer and kicker push game pieces into the shooter.
 *   <li>{@code CLEARING}: after feeding stops, the kicker reverses briefly so nothing is left
 *       half-fed (the 2026 CLEARING_KICKER behaviour), then the indexer goes idle.
 *   <li>{@code EJECTING}: both reverse.
 *   <li>{@code FAULT} / {@code DISABLED} / {@code SYSID}: as for the other mechanisms.
 * </ul>
 */
public class Indexer implements Mechanism {
  public enum Goal {
    IDLE,
    FEED,
    EJECT
  }

  public enum State {
    DISABLED,
    FAULT,
    IDLE,
    FEEDING,
    CLEARING,
    EJECTING,
    SYSID
  }

  private enum Motor {
    SPINDEXER,
    KICKER
  }

  private final IndexerIO io;
  private final IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();
  private final SysIdRoutine spindexerSysId;
  private final SysIdRoutine kickerSysId;
  private final Timer stateTimer = new Timer();
  private final Alert disconnectedAlert =
      new Alert("indexer-disconnected", "Indexer motor disconnected.", Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.IDLE;
  private Motor sysIdMotor = null;

  public Indexer(IndexerIO io) {
    this.io = io;
    spindexerSysId =
        new SysIdRoutine(
            "Indexer/Spindexer",
            this,
            voltage -> runSysIdVoltage(Motor.SPINDEXER, voltage),
            () -> sysIdMotor = null,
            direction -> false,
            SYSID_CONFIG);
    kickerSysId =
        new SysIdRoutine(
            "Indexer/Kicker",
            this,
            voltage -> runSysIdVoltage(Motor.KICKER, voltage),
            () -> sysIdMotor = null,
            direction -> false,
            SYSID_CONFIG);
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setGoal(Goal newGoal) {
    goal = newGoal;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean isFeeding() {
    return state == State.FEEDING;
  }

  public SysIdRoutine getSpindexerSysIdRoutine() {
    return spindexerSysId;
  }

  public SysIdRoutine getKickerSysIdRoutine() {
    return kickerSysId;
  }

  /** Holds a goal while the command runs, then idles (clearing the kicker after a feed). */
  public Command hold(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(Goal.IDLE))
        .named("Indexer Hold " + target);
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Indexer", inputs);

    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    applyOutput();

    disconnectedAlert.set(state == State.FAULT);
    Logger.recordOutput("Indexer/State", state);
    Logger.recordOutput("Indexer/Goal", goal);
  }

  private State nextState() {
    if (!inputs.spindexerConnected
        || !inputs.kickerLeaderConnected
        || !inputs.kickerFollowerConnected) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdMotor != null) {
      return State.SYSID;
    }
    return switch (goal) {
      case FEED -> State.FEEDING;
      case EJECT -> State.EJECTING;
      case IDLE -> {
        boolean justFed = state == State.FEEDING;
        boolean stillClearing = state == State.CLEARING && !stateTimer.hasElapsed(CLEAR_TIME);
        yield justFed || stillClearing ? State.CLEARING : State.IDLE;
      }
    };
  }

  private void applyOutput() {
    switch (state) {
      case DISABLED, FAULT, IDLE -> io.stop();
      case FEEDING -> {
        io.setSpindexerVoltage(SPINDEXER_FEED_VOLTAGE);
        io.setKickerVoltage(KICKER_FEED_VOLTAGE);
      }
      case CLEARING -> {
        io.setSpindexerVoltage(Volts.zero());
        io.setKickerVoltage(KICKER_CLEAR_VOLTAGE);
      }
      case EJECTING -> {
        io.setSpindexerVoltage(SPINDEXER_EJECT_VOLTAGE);
        io.setKickerVoltage(KICKER_EJECT_VOLTAGE);
      }
      case SYSID -> {
        // The SysId command drives one motor; the other stays neutral.
      }
    }
  }

  private void runSysIdVoltage(Motor motor, org.wpilib.units.measure.Voltage voltage) {
    sysIdMotor = motor;
    if (motor == Motor.SPINDEXER) {
      io.setSpindexerVoltage(voltage);
      io.setKickerVoltage(Volts.zero());
    } else {
      io.setKickerVoltage(voltage);
      io.setSpindexerVoltage(Volts.zero());
    }
  }
}
