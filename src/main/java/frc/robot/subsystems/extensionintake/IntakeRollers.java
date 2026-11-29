package frc.robot.subsystems.extensionintake;

import static frc.robot.subsystems.extensionintake.ExtensionIntakeConstants.Rollers.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.Mechanism2dCompat;
import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * Intake rollers with game piece detection, driven by their own state machine.
 *
 * <ul>
 *   <li>{@code IDLE}: no piece; neutral (coast).
 *   <li>{@code INTAKING}: intake voltage until a stall marks a piece.
 *   <li>{@code HAS_PIECE}: hold voltage keeps the piece seated.
 *   <li>{@code EJECTING}: eject voltage; the piece is cleared after the eject time.
 *   <li>{@code FAULT} / {@code DISABLED} / {@code SYSID}: as for the other mechanisms.
 * </ul>
 */
public class IntakeRollers implements Mechanism {
  public enum Goal {
    IDLE,
    INTAKE,
    /** Spin forward continuously to feed pieces into the indexer, clearing any latched piece. */
    FEED,
    EJECT,
    /** Treat the intake as holding a piece (for example a preload) and hold it. */
    HOLD
  }

  public enum State {
    DISABLED,
    FAULT,
    IDLE,
    INTAKING,
    FEEDING,
    HAS_PIECE,
    EJECTING,
    SYSID
  }

  private final IntakeRollersIO io;
  private final IntakeRollersIOInputsAutoLogged inputs = new IntakeRollersIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;
  private final StallDetector pieceDetector = new StallDetector(PIECE_CURRENT, PIECE_DEBOUNCE);
  private final Timer stateTimer = new Timer();
  private final Alert disconnectedAlert =
      new Alert(
          "extensionintake-rollers-disconnected",
          "Extension intake roller motor disconnected.",
          Alert.Level.HIGH);

  private final LoggedMechanism2d mechanism = new LoggedMechanism2d(Meters.of(1.2), Meters.of(0.8));
  private final LoggedMechanismLigament2d[] rollerSpokes = new LoggedMechanismLigament2d[4];

  private State state = State.DISABLED;
  private Goal goal = Goal.IDLE;
  private boolean hasPiece = false;
  private boolean sysIdActive = false;

  public IntakeRollers(IntakeRollersIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "ExtensionIntake/Rollers",
            this,
            this::runSysIdVoltage,
            this::endSysId,
            direction -> state == State.FAULT || RobotState.isDisabled(),
            SYSID_CONFIG);
    LoggedMechanismRoot2d hub = mechanism.getRoot("RollerHub", Meters.of(1.02), Meters.of(0.16));
    for (int i = 0; i < 4; i++) {
      rollerSpokes[i] =
          hub.append(
              new LoggedMechanismLigament2d(
                  "RollerSpoke" + i,
                  Inches.of(2.0),
                  Degrees.of(90.0 * i),
                  4.0,
                  new Color8Bit(Color.DARK_GRAY)));
    }
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setGoal(Goal newGoal) {
    if (newGoal == Goal.HOLD) {
      hasPiece = true;
    } else if (newGoal == Goal.FEED) {
      hasPiece = false;
    }
    goal = newGoal;
  }

  /** Clears the latched game-piece flag (for example after handing off to another mechanism). */
  public void clearPiece() {
    hasPiece = false;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean hasGamePiece() {
    return hasPiece;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  /** Holds a goal while the command runs, then returns to IDLE. */
  public Command hold(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(Goal.IDLE))
        .named("ExtensionIntakeRollers Hold " + target);
  }

  /** Intakes until a piece is detected (or fault), then idles (which keeps holding it). */
  public Command intakeUntilPiece() {
    return run(coroutine -> {
          setGoal(Goal.INTAKE);
          coroutine.waitUntil(() -> hasGamePiece() || state == State.FAULT);
        })
        .whenExited(() -> setGoal(Goal.IDLE))
        .named("ExtensionIntakeRollers Intake Until Piece");
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("ExtensionIntake/Rollers", inputs);

    updateDetectors();
    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    applyOutput();

    Color8Bit color =
        switch (state) {
          case INTAKING, FEEDING -> new Color8Bit(Color.CHARTREUSE);
          case HAS_PIECE -> new Color8Bit(Color.DARK_ORANGE);
          case EJECTING -> new Color8Bit(Color.CRIMSON);
          case FAULT -> new Color8Bit(Color.DARK_RED);
          default -> new Color8Bit(Color.DARK_GRAY);
        };
    double deg = inputs.position.in(Degrees);
    for (int i = 0; i < 4; i++) {
      rollerSpokes[i].setAngle(deg + 90.0 * i);
      rollerSpokes[i].setColor(color);
    }
    disconnectedAlert.set(state == State.FAULT);
    Mechanism2dCompat.recordOutput("ExtensionIntake/Rollers/Mechanism2d", mechanism);
    Logger.recordOutput("ExtensionIntake/Rollers/State", state);
    Logger.recordOutput("ExtensionIntake/Rollers/Goal", goal);
    Logger.recordOutput("ExtensionIntake/Rollers/HasPiece", hasPiece);
  }

  private void updateDetectors() {
    if (state == State.INTAKING && stateTimer.hasElapsed(SPINUP_GRACE)) {
      boolean barelyMoving =
          inputs.velocity.abs(RotationsPerSecond) < PIECE_VELOCITY.in(RotationsPerSecond);
      if (pieceDetector.update(inputs.statorCurrent, barelyMoving)) {
        hasPiece = true;
      }
    } else {
      pieceDetector.reset();
    }
    if (state == State.EJECTING && stateTimer.hasElapsed(EJECT_TIME)) {
      hasPiece = false;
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
    return switch (goal) {
      case EJECT -> State.EJECTING;
      case FEED -> State.FEEDING;
      case INTAKE -> hasPiece ? State.HAS_PIECE : State.INTAKING;
      case IDLE, HOLD -> hasPiece ? State.HAS_PIECE : State.IDLE;
    };
  }

  private void applyOutput() {
    switch (state) {
      case DISABLED, FAULT, IDLE -> io.stop();
      case INTAKING, FEEDING -> io.setVoltage(INTAKE_VOLTAGE);
      case HAS_PIECE -> io.setVoltage(HOLD_VOLTAGE);
      case EJECTING -> io.setVoltage(EJECT_VOLTAGE);
      case SYSID -> {
        // The SysId command drives the motor.
      }
    }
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
}
