package frc.robot.subsystems.canrange;

import static frc.robot.subsystems.canrange.CanRangeConstants.DETECT_DEBOUNCE;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.signals.MeasurementHealthValue;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.units.measure.Distance;
import org.wpilib.util.Alert;

/**
 * CANrange Time-of-Flight game-piece / proximity sensor wrapper with software debounce, disconnect
 * alert, and AdvantageKit logging.
 *
 * <p>Registered as a periodic sensor (not an exclusive {@code Mechanism}) so intake, indexer, LEDs,
 * superstructure, and autonomous commands can all query {@link #isDetected()} concurrently.
 */
public class CanRange {
  private final String name;
  private final CanRangeIO io;
  private final CanRangeIOInputsAutoLogged inputs = new CanRangeIOInputsAutoLogged();
  private final Debouncer detectDebouncer =
      new Debouncer(DETECT_DEBOUNCE.in(Seconds), DebounceType.BOTH);
  private final Alert disconnectedAlert;

  private boolean detected = false;

  public CanRange(CanRangeIO io) {
    this("CanRange", io);
  }

  public CanRange(String name, CanRangeIO io) {
    this.name = name;
    this.io = io;
    this.disconnectedAlert =
        new Alert(
            "canrange-disconnected-" + name,
            name + " CANrange sensor disconnected.",
            Alert.Level.MEDIUM);
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  /** Debounced game-piece / object detection (false if the sensor is disconnected). */
  public boolean isDetected() {
    return detected;
  }

  /** Latest measured distance to the target. */
  public Distance getDistance() {
    return inputs.distance;
  }

  public boolean isConnected() {
    return inputs.connected;
  }

  public boolean isHealthy() {
    return inputs.connected && inputs.health != MeasurementHealthValue.Bad;
  }

  /** Commands v3 trigger that fires when a game piece is detected. */
  public Trigger detectedTrigger() {
    return new Trigger(this::isDetected);
  }

  /** Sets the simulated distance (useful for sim tests or injecting game pieces). */
  public void setSimulatedDistance(Distance distance) {
    io.setSimulatedDistance(distance);
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(name, inputs);

    disconnectedAlert.set(!inputs.connected);
    boolean rawDetected = inputs.connected && inputs.hardwareDetected;
    detected = detectDebouncer.calculate(rawDetected);

    Logger.recordOutput(name + "/Detected", detected);
    Logger.recordOutput(name + "/Healthy", isHealthy());
  }
}
