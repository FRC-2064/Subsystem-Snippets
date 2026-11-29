package frc.robot.subsystems.leds;

import static frc.robot.subsystems.leds.LedConstants.*;

import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;

/**
 * State-driven CANdle LED controller.
 *
 * <p>Rather than sprinkling LED calls throughout every subsystem, pass live boolean status
 * suppliers at construction time. Every loop {@link Leds} evaluates them in strict priority order
 * (faults > vision offline > climb > shooter ready > game piece > intaking > disabled alliance >
 * idle) and only sends a CANdle control request when the active {@link Pattern} changes.
 */
public class Leds implements Mechanism {
  /** Priority-ordered robot status patterns. */
  public enum Pattern {
    FAULT,
    VISION_OFFLINE,
    CLIMBED,
    CLIMBING,
    READY_TO_SHOOT,
    AIMING,
    HAS_GAME_PIECE,
    INTAKING,
    DISABLED_RED,
    DISABLED_BLUE,
    DISABLED_NO_ALLIANCE,
    IDLE_RED,
    IDLE_BLUE,
    IDLE_NO_ALLIANCE,
    OFF
  }

  /** Read-only robot state signals queried each loop to pick the highest-priority LED pattern. */
  public record StatusSuppliers(
      BooleanSupplier hasFault,
      BooleanSupplier visionOffline,
      BooleanSupplier climbed,
      BooleanSupplier climbing,
      BooleanSupplier readyToShoot,
      BooleanSupplier aiming,
      BooleanSupplier hasGamePiece,
      BooleanSupplier intaking) {}

  private final LedIO io;
  private final LedIOInputsAutoLogged inputs = new LedIOInputsAutoLogged();
  private final StatusSuppliers status;

  private Pattern activePattern = null;
  private Pattern overridePattern = null;

  public Leds(LedIO io, StatusSuppliers status) {
    this.io = io;
    this.status = status;
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public Pattern getActivePattern() {
    return activePattern == null ? Pattern.OFF : activePattern;
  }

  /** Temporarily overrides the automatic status pattern while the command runs. */
  public Command override(Pattern pattern) {
    return run(coroutine -> {
          overridePattern = pattern;
          coroutine.park();
        })
        .whenExited(() -> overridePattern = null)
        .named("LED Override: " + pattern);
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Leds", inputs);

    Pattern next = overridePattern != null ? overridePattern : selectPattern();
    if (next != activePattern) {
      applyPattern(next);
      activePattern = next;
    }

    Logger.recordOutput("Leds/Pattern", activePattern);
    Logger.recordOutput("Leds/OverrideActive", overridePattern != null);
  }

  private Pattern selectPattern() {
    if (status.hasFault().getAsBoolean()) {
      return Pattern.FAULT;
    }
    if (RobotState.isDisabled()) {
      if (status.visionOffline().getAsBoolean()) {
        return Pattern.VISION_OFFLINE;
      }
      return MatchState.getAlliance()
          .map(alliance -> alliance == Alliance.RED ? Pattern.DISABLED_RED : Pattern.DISABLED_BLUE)
          .orElse(Pattern.DISABLED_NO_ALLIANCE);
    }
    if (status.climbed().getAsBoolean()) {
      return Pattern.CLIMBED;
    }
    if (status.climbing().getAsBoolean()) {
      return Pattern.CLIMBING;
    }
    if (status.readyToShoot().getAsBoolean()) {
      return Pattern.READY_TO_SHOOT;
    }
    if (status.aiming().getAsBoolean()) {
      return Pattern.AIMING;
    }
    if (status.hasGamePiece().getAsBoolean()) {
      return Pattern.HAS_GAME_PIECE;
    }
    if (status.intaking().getAsBoolean()) {
      return Pattern.INTAKING;
    }
    return MatchState.getAlliance()
        .map(alliance -> alliance == Alliance.RED ? Pattern.IDLE_RED : Pattern.IDLE_BLUE)
        .orElse(Pattern.IDLE_NO_ALLIANCE);
  }

  private void applyPattern(Pattern pattern) {
    switch (pattern) {
      case FAULT -> io.setStrobe(RED, FAST_STROBE_RATE);
      case VISION_OFFLINE -> io.setStrobe(ORANGE, SLOW_STROBE_RATE);
      case CLIMBED -> io.setRainbow(RAINBOW_RATE);
      case CLIMBING -> io.setLarson(PURPLE, LARSON_SIZE, LARSON_RATE);
      case READY_TO_SHOOT -> io.setStrobe(GREEN, FAST_STROBE_RATE);
      case AIMING -> io.setSolid(GOLD);
      case HAS_GAME_PIECE -> io.setSolid(GREEN);
      case INTAKING -> io.setFade(CYAN, FADE_RATE);
      case DISABLED_RED -> io.setFade(RED, FADE_RATE);
      case DISABLED_BLUE -> io.setFade(BLUE, FADE_RATE);
      case DISABLED_NO_ALLIANCE -> io.setFade(WHITE, FADE_RATE);
      case IDLE_RED -> io.setSolid(RED.scaleBrightness(0.3));
      case IDLE_BLUE -> io.setSolid(BLUE.scaleBrightness(0.3));
      case IDLE_NO_ALLIANCE -> io.setSolid(WHITE.scaleBrightness(0.2));
      case OFF -> io.clear();
    }
  }
}
